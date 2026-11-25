//! The path manager as a node, on a runtime the program made, offered as the crate offers it:
//! attached nodes send it estimates and a mission, and hear what it sends.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_path_managers::MANAGER;
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

#[derive(Ports)]
struct Vehicle {
    estimate: Output<Motion>,
    mission: Output<[Waypoint], Mission>,
}

#[derive(Ports)]
struct Listener {
    trajectory: Input<Trajectory>,
    navigation: Input<Navigation>,
}

/// Estimates a sixteenth of a second apart in their own time, from 1 s, of a vehicle on the
/// ground at the origin: sent as fast as they go, so that no wall clock could give these times.
fn at(n: u32) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, ..Motion::ORIGIN }
}

fn mission() -> [Waypoint; 1] {
    [Waypoint { position: [2.0, 0.0, -1.0], yaw: 0.0, speed: 1.0, hold_seconds: 0.0, hold_forever: false }]
}

/// A runtime with a path manager of `settings`, wired to attached nodes.
fn started(name: &str, settings: Value) -> triq::Result<(Runtime, Vehicle, Listener)> {
    let rt = Runtime::builder(&format!("{name}{}", std::process::id())).start()?;
    triq_algorithm_path_managers::offer(&rt)?;
    rt.spawn_kind(MANAGER, "manager", Placement::Dedicated, settings)?;
    let (vehicle, listener): (Vehicle, Listener) = (rt.attach("vehicle")?, rt.attach("listener")?);
    rt.connect("vehicle/estimate", "manager/estimate")?;
    rt.connect("vehicle/mission", "manager/mission")?;
    rt.connect("manager/trajectory", "listener/trajectory")?;
    rt.connect("manager/navigation", "listener/navigation")?;
    Ok((rt, vehicle, listener))
}

/// The next of what it sends, both halves, which must be of one moment.
fn next(listener: &Listener) -> triq::Result<(Trajectory, Navigation)> {
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut trajectory = None;
    loop {
        if trajectory.is_none() {
            trajectory = listener.trajectory.recv()?.map(|sample| *sample);
        }
        if let Some(trajectory) = trajectory
            && let Some(navigation) = listener.navigation.recv()?
        {
            assert_eq!(trajectory.time, navigation.time);
            return Ok((trajectory, *navigation));
        }
        assert!(Instant::now() < deadline, "nothing was sent within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Wait until the node has taken `count` samples on its input `port`.
fn wait_until_taken(rt: &Runtime, port: &str, count: u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let taken: u64 = rt
            .inventory()
            .nodes
            .into_iter()
            .filter(|node| node.name == "manager")
            .flat_map(|node| node.inputs)
            .filter(|input| input.port.name == port)
            .flat_map(|input| input.sources)
            .map(|source| source.received)
            .sum();
        if taken >= count {
            return;
        }
        assert!(Instant::now() < deadline, "the node took {taken} of {count} on {port} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// The node's last error, once it has one that says `what`.
fn reported(rt: &Runtime, what: &str) -> String {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "manager").expect("the node is there");
        if let Some(problem) = node.last_error.filter(|problem| problem.contains(what)) {
            return problem;
        }
        assert!(Instant::now() < deadline, "no error about {what} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn it_answers_each_estimate_with_its_time_once_it_has_a_mission_and_not_before() -> triq::Result {
    let (rt, vehicle, listener) = started("manager", json!({ "takeoff_height": 1.0 }))?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == MANAGER));
    for n in 0..4 {
        vehicle.estimate.send(at(n))?;
    }
    wait_until_taken(&rt, "estimate", 4);
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 3, repeat: false })?;
    wait_until_taken(&rt, "mission", 1);
    for n in 4..12 {
        vehicle.estimate.send(at(n))?;
    }
    // The first answer is to the first estimate after the mission: on the ground, it takes off.
    let (trajectory, navigation) = next(&listener)?;
    assert_eq!(trajectory, Trajectory { time: at(4).time, ..Trajectory::default() });
    assert_eq!(navigation, Navigation { time: at(4).time, phase: phases::TAKING_OFF, waypoint: -1 });
    for n in 5..12 {
        assert_eq!(next(&listener)?.1.time, at(n).time);
    }
    // The same mission again, as a planner sends it, changes nothing.
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 3, repeat: false })?;
    wait_until_taken(&rt, "mission", 2);
    vehicle.estimate.send(at(12))?;
    assert_eq!(next(&listener)?.1, Navigation { time: at(12).time, phase: phases::TAKING_OFF, waypoint: -1 });
    Ok(())
}

/// How many times the node has been run.
fn runs(rt: &Runtime) -> u64 {
    rt.inventory().nodes.into_iter().find(|node| node.name == "manager").map_or(0, |node| node.runs)
}

#[test]
fn of_what_waits_it_takes_the_newest_mission_first_and_answers_every_estimate_in_one_run() -> triq::Result {
    // Paused, the node hears nothing until all of this waits for it at once: a mission north, then
    // one east, then five estimates of a vehicle 3 m up, above the height it takes off to.
    let (rt, vehicle, listener) = started("manager-waiting", Value::Null)?;
    rt.pause("manager")?;
    let to = |position| [Waypoint { position, yaw: 0.0, speed: 1.0, hold_seconds: 0.0, hold_forever: false }];
    vehicle.mission.send_slice_with(&to([50.0, 0.0, -3.0]), Mission { revision: 1, repeat: false })?;
    vehicle.mission.send_slice_with(&to([0.0, 50.0, -3.0]), Mission { revision: 2, repeat: false })?;
    for n in 0..5 {
        vehicle.estimate.send(Motion { position: [0.0, 0.0, -3.0], ..at(n) })?;
    }
    let before = runs(&rt);
    rt.resume("manager")?;
    for n in 0..5 {
        let (trajectory, navigation) = next(&listener)?;
        assert_eq!((navigation.time, navigation.phase, navigation.waypoint), (at(n).time, phases::FLYING, 0));
        assert!(n == 0 || (trajectory.velocity[1] > 0.0 && trajectory.velocity[0] == 0.0), "{trajectory:?}");
    }
    // Woken once for all of it, or twice, were it woken again with nothing.
    assert!(runs(&rt) - before <= 2, "{} runs", runs(&rt) - before);
    Ok(())
}

#[test]
fn an_estimate_of_the_last_time_or_less_than_a_second_before_it_is_passed_over() -> triq::Result {
    let (rt, vehicle, listener) = started("manager-passed", Value::Null)?;
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 0, repeat: false })?;
    wait_until_taken(&rt, "mission", 1);
    for motion in [at(4), at(4), at(3), at(5)] {
        vehicle.estimate.send(motion)?;
    }
    assert_eq!(next(&listener)?.0.time, at(4).time);
    assert_eq!(next(&listener)?.0.time, at(5).time);
    Ok(())
}

#[test]
fn its_action_is_a_setting_and_is_done_from_what_it_last_sent() -> triq::Result {
    let (rt, vehicle, listener) = started("manager-told", Value::Null)?;
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 0, repeat: false })?;
    wait_until_taken(&rt, "mission", 1);
    for n in 0..3 {
        vehicle.estimate.send(at(n))?;
    }
    for _ in 0..3 {
        assert_eq!(next(&listener)?.1.phase, phases::TAKING_OFF);
    }
    rt.set_params("manager", json!({ "action": "land" }))?;
    vehicle.estimate.send(at(3))?;
    assert_eq!(next(&listener)?.1.phase, phases::LANDING);
    // Settings it does not know, or cannot keep, are refused, and the old ones stay.
    assert!(rt.set_params("manager", json!({ "acton": "hold" })).is_err());
    assert!(rt.set_params("manager", json!({ "action": "hover" })).is_err());
    let problem = rt.set_params("manager", json!({ "takeoff_height": 0.0 })).unwrap_err().to_string();
    assert!(problem.contains("takeoff_height is 0"), "{problem}");
    vehicle.estimate.send(at(4))?;
    assert_eq!(next(&listener)?.1.phase, phases::LANDING);
    Ok(())
}

#[test]
fn once_it_has_landed_it_says_so_for_every_estimate() -> triq::Result {
    // Told to land as it takes off, from the ground, its reference comes down onto it at once; the
    // vehicle is still, so a second later it has landed. What it sends with LANDED, and only that,
    // says so, and it goes on saying so for every estimate.
    let (rt, vehicle, listener) = started("manager-landed", Value::Null)?;
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 0, repeat: false })?;
    wait_until_taken(&rt, "mission", 1);
    vehicle.estimate.send(at(0))?;
    assert_eq!(next(&listener)?.1.phase, phases::TAKING_OFF);
    rt.set_params("manager", json!({ "action": "land" }))?;
    // Fewer than the 32 an input keeps waiting: none is lost.
    for n in 1..=24 {
        vehicle.estimate.send(at(n))?;
    }
    let mut landed = None;
    while landed.is_none() {
        let (trajectory, navigation) = next(&listener)?;
        assert_eq!(trajectory.landed, navigation.phase == phases::LANDED, "{navigation:?}");
        landed = trajectory.landed.then_some(navigation.time);
    }
    let landed = landed.expect("it landed");
    loop {
        let (trajectory, navigation) = next(&listener)?;
        assert!(trajectory.landed && navigation.phase == phases::LANDED, "after {landed} s: {navigation:?}");
        if navigation.time == at(24).time {
            break;
        }
    }
    vehicle.estimate.send(at(25))?;
    let (trajectory, navigation) = next(&listener)?;
    assert_eq!((trajectory.time, trajectory.landed, navigation.phase), (at(25).time, true, phases::LANDED));
    Ok(())
}

#[test]
fn misspelt_or_bad_settings_make_no_node() -> triq::Result {
    let rt = Runtime::builder(&format!("manager-settings{}", std::process::id())).start()?;
    triq_algorithm_path_managers::offer(&rt)?;
    assert!(rt.spawn_kind(MANAGER, "misspelt", Placement::Dedicated, json!({ "takeof_height": 1.0 })).is_err());
    assert!(rt.spawn_kind(MANAGER, "slow", Placement::Dedicated, json!({ "limits": { "max_speed": 0.0 } })).is_err());
    assert!(rt.spawn_kind(MANAGER, "wiggly", Placement::Dedicated, json!({ "profile": "wiggly" })).is_err());
    rt.spawn_kind(MANAGER, "spline", Placement::Dedicated, json!({ "profile": { "spline": { "max_jerk": 5.0 } } }))?;
    Ok(())
}

#[test]
fn a_mission_it_cannot_fly_is_reported_on_the_node_and_changes_nothing() -> triq::Result {
    let (rt, vehicle, listener) = started("manager-refused", Value::Null)?;
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 0, repeat: false })?;
    wait_until_taken(&rt, "mission", 1);
    vehicle.estimate.send(at(0))?;
    let (first, _) = next(&listener)?;
    let slow = [Waypoint { speed: 0.0, ..mission()[0] }];
    vehicle.mission.send_slice_with(&slow, Mission { revision: 1, repeat: false })?;
    assert_eq!(reported(&rt, "speed"), "waypoint 0's speed is 0: it must be more than zero");
    vehicle.mission.send_slice_with(&[], Mission { revision: 2, repeat: false })?;
    assert_eq!(reported(&rt, "no waypoints"), "the mission has no waypoints");
    // It goes on taking off as it was.
    vehicle.estimate.send(at(1))?;
    let (trajectory, navigation) = next(&listener)?;
    assert_eq!(navigation.phase, phases::TAKING_OFF);
    assert!(trajectory.position[2] < first.position[2]);
    Ok(())
}

#[test]
fn an_estimate_whose_time_is_not_a_number_is_reported_and_passed_over() -> triq::Result {
    let (rt, vehicle, listener) = started("manager-nan", Value::Null)?;
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 0, repeat: false })?;
    wait_until_taken(&rt, "mission", 1);
    for motion in [at(0), Motion { time: f64::NAN, ..at(1) }, at(2)] {
        vehicle.estimate.send(motion)?;
    }
    assert_eq!(next(&listener)?.0.time, at(0).time);
    assert_eq!(next(&listener)?.0.time, at(2).time);
    assert!(reported(&rt, "time").contains("NaN"));
    Ok(())
}

/// The node's count of errors, and its last, once it has `count` of them.
fn errors(rt: &Runtime, count: u64) -> (u64, Option<String>) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "manager").expect("the node is there");
        if node.errors >= count {
            return (node.errors, node.last_error);
        }
        assert!(Instant::now() < deadline, "{} errors of {count} within five seconds", node.errors);
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Send the estimates `estimates` and wait for each to be answered.
fn answered(vehicle: &Vehicle, listener: &Listener, estimates: std::ops::Range<u32>) -> triq::Result {
    for n in estimates {
        vehicle.estimate.send(at(n))?;
        next(listener)?;
    }
    Ok(())
}

#[test]
fn that_it_flies_a_waypoint_at_the_least_height_is_said_when_it_becomes_so_and_never_in_place_of_a_refusal()
-> triq::Result {
    // Its mission's one waypoint is 1 m up. A least height of 1.5 m puts it lower: the node says it
    // flies it at that height once, when it becomes so, not in every run, 400 times a second at
    // 400 Hz. A mission it cannot fly is said, and not overwritten by that again. Back at half a
    // metre the waypoint is not lower; at 1.5 m again, told while the node is paused with a mission
    // it cannot fly waiting for it, the node says the refusal in that run, and that the waypoint is
    // lower in a later one: four things said in all. The node may be run with nothing to take, and
    // says what it has to then.
    let (rt, vehicle, listener) = started("manager-low", Value::Null)?;
    vehicle.mission.send_slice_with(&mission(), Mission { revision: 0, repeat: false })?;
    wait_until_taken(&rt, "mission", 1);
    answered(&vehicle, &listener, 0..4)?;
    rt.set_params("manager", json!({ "min_height": 1.5 }))?;
    answered(&vehicle, &listener, 4..20)?;
    let low = "waypoint 0 is 1 m above the ground, lower than min_height, 1.5 m";
    let (count, said) = errors(&rt, 1);
    assert!(count == 1 && said.as_deref().is_some_and(|said| said.contains(low)), "{count}: {said:?}");
    let slow = [Waypoint { speed: 0.0, ..mission()[0] }];
    vehicle.mission.send_slice_with(&slow, Mission { revision: 1, repeat: false })?;
    wait_until_taken(&rt, "mission", 2);
    answered(&vehicle, &listener, 20..36)?;
    let (count, said) = errors(&rt, 2);
    assert!(count == 2 && said.as_deref().is_some_and(|said| said.contains("speed")), "{count}: {said:?}");
    rt.set_params("manager", json!({}))?;
    answered(&vehicle, &listener, 36..38)?;
    rt.pause("manager")?;
    rt.set_params("manager", json!({ "min_height": 1.5 }))?;
    vehicle.mission.send_slice_with(&slow, Mission { revision: 2, repeat: false })?;
    vehicle.estimate.send(at(38))?;
    rt.resume("manager")?;
    next(&listener)?;
    answered(&vehicle, &listener, 39..55)?;
    let (count, said) = errors(&rt, 4);
    assert!(count == 4 && said.as_deref().is_some_and(|said| said.contains(low)), "{count}: {said:?}");
    Ok(())
}
