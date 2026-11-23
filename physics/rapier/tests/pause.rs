//! A body paused, resumed and removed, as the list of bodies and its outputs show it.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use triq::prelude::*;
use triq_message_types as wire;
use triq_physics_rapier::{MULTIROTOR, SINGLE_INTEGRATOR, WorldSettings, offer};

/// Going north at 1 m/s, as each body here is told before every step.
const NORTH: wire::Velocity = wire::Velocity { time: 0.0, linear: [1.0, 0.0, 0.0], angular: [0.0; 3] };

#[test]
fn a_paused_body_stays_listed_where_it_is_sends_nothing_and_carries_on_when_resumed() -> triq::Result {
    let runtime = Runtime::new(&unique("pause"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(SINGLE_INTEGRATOR, "ball", Placement::Dedicated, json!({ "position": [0.0, 0.0, -1.0] }))?;
    runtime.connect("bench/velocity", "ball/velocity")?;
    listen(&runtime, "ball")?;
    let mut last = next_state(&mut physics, &bench);
    for _ in 0..20 {
        bench.velocity.send(NORTH)?;
        last = next_state(&mut physics, &bench);
    }
    assert_eq!(last.velocity, [1.0, 0.0, 0.0]);
    runtime.pause("ball")?;
    bench.lists();
    for step in 1..=20 {
        bench.velocity.send(NORTH)?;
        let (time, list) = next_list(&mut physics, &bench);
        // The world goes on; the body stays where it was, and says nothing.
        assert!((time - last.time - f64::from(step) * DT).abs() < 1e-12, "{time}");
        assert_eq!(listed(&list, "ball").expect("still listed").position, last.position);
        assert!(bench.states().is_empty());
    }
    runtime.resume("ball")?;
    bench.velocity.send(NORTH)?;
    let resumed = next_state(&mut physics, &bench);
    // On at 1 m/s from where it stopped, at the world's time.
    assert!((resumed.position[0] - last.position[0] - DT).abs() < 1e-12, "{resumed:?}");
    assert!((resumed.time - last.time - 21.0 * DT).abs() < 1e-12, "{}", resumed.time);
    Ok(())
}

#[test]
fn what_a_paused_body_heard_grows_old_while_it_is_paused() -> triq::Result {
    let runtime = Runtime::new(&unique("old"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(SINGLE_INTEGRATOR, "ball", Placement::Dedicated, json!({ "position": [0.0, 0.0, -1.0] }))?;
    runtime.connect("bench/velocity", "ball/velocity")?;
    listen(&runtime, "ball")?;
    let start = next_state(&mut physics, &bench);
    runtime.pause("ball")?;
    physics.step()?;
    bench.velocity.send(NORTH)?;
    // Paused for longer than its timeout of 100 steps, after it last heard anything.
    for _ in 0..150 {
        physics.step()?;
    }
    bench.states();
    runtime.resume("ball")?;
    let resumed = next_state(&mut physics, &bench);
    assert_eq!((resumed.position, resumed.velocity), (start.position, [0.0; 3]));
    Ok(())
}

#[test]
fn a_paused_node_given_settings_that_can_be_a_body_has_a_paused_one() -> triq::Result {
    let runtime = Runtime::new(&unique("later"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(MULTIROTOR, "quad", Placement::Dedicated, json!({ "model": { "mass": 0.0 } }))?;
    listen(&runtime, "quad")?;
    runtime.pause("quad")?;
    runtime.set_params("quad", json!({ "position": [0.0, 0.0, -10.0] }))?;
    // Paused in the air, it does not fall.
    for _ in 0..10 {
        let (_, list) = next_list(&mut physics, &bench);
        assert_eq!(listed(&list, "quad").expect("listed").position, [0.0, 0.0, -10.0]);
        assert!(bench.states().is_empty(), "a paused body sends nothing");
    }
    runtime.resume("quad")?;
    assert!(next_state(&mut physics, &bench).position[2] > -10.0);
    Ok(())
}

#[test]
fn a_removed_body_leaves_the_world_and_its_node_ends() -> triq::Result {
    let runtime = Runtime::new(&unique("remove"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    for name in ["gone", "kept"] {
        runtime.spawn_kind(SINGLE_INTEGRATOR, name, Placement::Dedicated, json!({ "position": [0.0, 0.0, -1.0] }))?;
        runtime.connect("bench/velocity", &format!("{name}/velocity"))?;
    }
    bench.velocity.send(NORTH)?;
    let (_, list) = next_list(&mut physics, &bench);
    assert_eq!(list.len(), 2);
    runtime.remove("gone")?;
    assert!(node(&runtime, "gone").is_none());
    bench.velocity.send(NORTH)?;
    let (_, list) = next_list(&mut physics, &bench);
    let names: Vec<&str> = list.iter().map(|body| body.name()).collect();
    assert_eq!(names, ["kept"]);
    // The other goes on as it was told.
    assert!((list[0].position[0] - 2.0 * DT).abs() < 1e-12, "{:?}", list[0].position);
    // A body asked for under the name again is a new one, where it is asked to start.
    runtime.spawn_kind(SINGLE_INTEGRATOR, "gone", Placement::Dedicated, json!({ "position": [0.0, 0.0, -1.0] }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert_eq!(listed(&list, "gone").expect("listed").position, [0.0, 0.0, -1.0]);
    Ok(())
}
