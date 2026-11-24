//! The planner as a node, on a runtime the program made, offered as the crate offers it: an
//! attached node hears its mission; and the planner wired to a path manager flies it.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_path_managers::MANAGER;
use triq_algorithm_path_planners::PLANNER;
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

#[derive(Ports)]
struct Manager {
    mission: Input<[Waypoint], Mission>,
}

/// The next mission on `input`, with what came beside it.
fn next(input: &Input<[Waypoint], Mission>) -> triq::Result<(Vec<Waypoint>, Mission)> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(sample) = input.recv()? {
            return Ok((sample.to_vec(), *sample.header()));
        }
        assert!(Instant::now() < deadline, "no mission within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn two() -> Value {
    json!({ "waypoints": [{ "position": [1.0, 0.0, -2.0] }, { "position": [1.0, 1.0, -2.0], "yaw": 1.5 }], "repeat": true })
}

fn waypoint(position: [f64; 3], yaw: f64) -> Waypoint {
    Waypoint { position, yaw, speed: 3.0, hold_seconds: 0.0, hold_forever: false }
}

/// A runtime with a planner of `settings`, wired to an attached node.
fn started(name: &str, settings: Value) -> triq::Result<(Runtime, Manager)> {
    let rt = Runtime::builder(&format!("{name}{}", std::process::id())).start()?;
    triq_algorithm_path_planners::offer(&rt)?;
    rt.spawn_kind(PLANNER, "planner", Placement::Dedicated, settings)?;
    let manager: Manager = rt.attach("manager")?;
    rt.connect("planner/mission", "manager/mission")?;
    Ok((rt, manager))
}

#[test]
fn it_sends_its_mission_every_second_and_counts_the_changes_to_its_settings() -> triq::Result {
    let (rt, manager) = started("planner", two())?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == PLANNER));
    let heard = next(&manager.mission)?;
    let first = Instant::now();
    let both = vec![waypoint([1.0, 0.0, -2.0], 0.0), waypoint([1.0, 1.0, -2.0], 1.5)];
    assert_eq!(heard, (both.clone(), Mission { revision: 0, repeat: true }));
    // Again a second later, the same mission: no sooner than half a second, and no later than two
    // and a half, which a machine busy with other builds may take.
    assert_eq!(next(&manager.mission)?, (both, Mission { revision: 0, repeat: true }));
    let again = first.elapsed();
    assert!(again >= Duration::from_millis(500) && again <= Duration::from_millis(2500), "again after {again:?}");
    // New settings are a new revision; what was sent before them may still be on its way.
    let mut three = two();
    three["waypoints"].as_array_mut().unwrap().push(json!({ "position": [0.0, 1.0, -2.0] }));
    rt.set_params("planner", three.clone())?;
    let (waypoints, mission) = loop {
        let (waypoints, mission) = next(&manager.mission)?;
        if mission.revision != 0 {
            break (waypoints, mission);
        }
    };
    assert_eq!((waypoints.len(), mission), (3, Mission { revision: 1, repeat: true }));
    // The same settings again are not a change.
    rt.set_params("planner", three)?;
    assert_eq!(next(&manager.mission)?.1.revision, 1);
    Ok(())
}

#[test]
fn bad_or_misspelt_settings_are_refused_and_the_old_mission_stays() -> triq::Result {
    let rt = Runtime::builder(&format!("planner-settings{}", std::process::id())).start()?;
    triq_algorithm_path_planners::offer(&rt)?;
    let misspelt = json!({ "waypoints": [{ "postion": [1.0, 0.0, -2.0] }] });
    assert!(rt.spawn_kind(PLANNER, "misspelt", Placement::Dedicated, misspelt).is_err());
    let still = json!({ "waypoints": [{ "position": [1.0, 0.0, -2.0], "speed": 0.0 }] });
    let problem = rt.spawn_kind(PLANNER, "still", Placement::Dedicated, still.clone()).unwrap_err().to_string();
    assert!(problem.contains("waypoints[0].speed is 0"), "{problem}");
    let many: Vec<Value> = (0..1025).map(|n| json!({ "position": [f64::from(n), 0.0, -2.0] })).collect();
    assert!(rt.spawn_kind(PLANNER, "many", Placement::Dedicated, json!({ "waypoints": many })).is_err());
    drop(rt);

    let (rt, manager) = started("planner-kept", two())?;
    let problem = rt.set_params("planner", still).unwrap_err().to_string();
    assert!(problem.contains("waypoints[0].speed is 0"), "{problem}");
    assert!(rt.set_params("planner", json!({ "repeats": true })).is_err());
    for _ in 0..2 {
        let (waypoints, mission) = next(&manager.mission)?;
        assert_eq!((waypoints.len(), mission), (2, Mission { revision: 0, repeat: true }));
    }
    Ok(())
}

#[derive(Ports)]
struct Vehicle {
    estimate: Output<Motion>,
}

#[derive(Ports)]
struct Listener {
    trajectory: Input<Trajectory>,
    navigation: Input<Navigation>,
}

/// What the manager sent for the estimate of `time`, passing over what it sent before.
fn answer(listener: &Listener, time: f64) -> triq::Result<Option<(Trajectory, Navigation)>> {
    let deadline = Instant::now() + Duration::from_millis(20);
    let (mut trajectory, mut navigation) = (None, None);
    while Instant::now() < deadline {
        while let Some(sample) = listener.trajectory.recv()? {
            trajectory = Some(*sample).filter(|sample| sample.time == time);
        }
        while let Some(sample) = listener.navigation.recv()? {
            navigation = Some(*sample).filter(|sample| sample.time == time);
        }
        if let (Some(trajectory), Some(navigation)) = (trajectory, navigation) {
            return Ok(Some((trajectory, navigation)));
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    Ok(None)
}

#[test]
fn wired_to_a_path_manager_it_is_flown_through_its_mission() -> triq::Result {
    // The vehicle starts on the ground and is then exactly where it is sent. Its estimates are a
    // sixteenth of a second apart in their own time, each sent once the last was answered.
    let rt = Runtime::builder(&format!("flight{}", std::process::id())).start()?;
    triq_algorithm_path_planners::offer(&rt)?;
    triq_algorithm_path_managers::offer(&rt)?;
    let route = json!({ "waypoints": [{ "position": [2.0, 0.0, -2.0], "hold_seconds": 0.5 }, { "position": [2.0, 2.0, -2.0] }] });
    rt.spawn_kind(PLANNER, "planner", Placement::Dedicated, route)?;
    rt.spawn_kind(MANAGER, "manager", Placement::Dedicated, json!({ "takeoff_hold_seconds": 0.5 }))?;
    let (vehicle, listener): (Vehicle, Listener) = (rt.attach("vehicle")?, rt.attach("listener")?);
    rt.connect("planner/mission", "manager/mission")?;
    rt.connect("vehicle/estimate", "manager/estimate")?;
    rt.connect("manager/trajectory", "listener/trajectory")?;
    rt.connect("manager/navigation", "listener/navigation")?;

    // Silent until it hears the planner, which sends within a second of starting. An estimate of
    // the same time as the last is passed over, so each one waited with is a moment later.
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut n = 0;
    let mut sent = loop {
        let time = f64::from(n) / 16.0;
        vehicle.estimate.send(Motion { time, ..Motion::ORIGIN })?;
        if let Some(sent) = answer(&listener, time)? {
            break sent;
        }
        n += 1;
        assert!(Instant::now() < deadline, "the manager sent nothing within five seconds");
    };
    let mut done = vec![(sent.1.phase, sent.1.waypoint)];
    for n in n + 1..n + 2000 {
        let time = f64::from(n) / 16.0;
        let at = Motion { time, position: sent.0.position, velocity: sent.0.velocity, ..Motion::ORIGIN };
        vehicle.estimate.send(at)?;
        let deadline = Instant::now() + Duration::from_secs(5);
        sent = loop {
            if let Some(sent) = answer(&listener, time)? {
                break sent;
            }
            assert!(Instant::now() < deadline, "no answer to the estimate of {time} s within five seconds");
        };
        let now = (sent.1.phase, sent.1.waypoint);
        if done.last() != Some(&now) {
            done.push(now);
        }
        if now == (phases::HOLDING, 1) {
            break;
        }
    }
    let expected = [
        (phases::TAKING_OFF, -1),
        (phases::TAKEOFF_HOLDING, -1),
        (phases::FLYING, 0),
        (phases::HOLDING, 0),
        (phases::FLYING, 1),
        (phases::HOLDING, 1),
    ];
    assert_eq!(done, expected);
    assert_eq!(sent.0.position, [2.0, 2.0, -2.0]);
    Ok(())
}
