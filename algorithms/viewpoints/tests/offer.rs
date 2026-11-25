//! The two kinds as nodes, on a runtime the test made, offered as the crate offers them: a `chase`
//! hears a motion and sends where a camera that follows it is, as a body's mounts are sent, and
//! a `shown` hears a motion and sends a list of one body.
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_viewpoints::{CHASE, SHOWN};
use triq_message_types::{Body, Motion, Mounts, World, XboxState, shapes};

#[derive(Ports)]
struct Bench {
    motion: Output<Motion>,
    controller: Output<XboxState>,
    mounts: Input<Mounts>,
    bodies: Input<[Body], World>,
}

/// What `take` gives next, within five seconds.
fn next<T>(mut take: impl FnMut() -> triq::Result<Option<T>>) -> triq::Result<T> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(heard) = take()? {
            return Ok(heard);
        }
        assert!(Instant::now() < deadline, "nothing within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn a_chase_sends_one_mount_for_each_motion_where_its_camera_is() -> triq::Result {
    let rt = Runtime::builder(&format!("chase{}", std::process::id())).start()?;
    triq_algorithm_viewpoints::offer(&rt)?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == CHASE));
    rt.spawn_kind(CHASE, "eye", Placement::Dedicated, json!({ "distance": 10.0, "elevation": 0.0, "lag": 0.0 }))?;
    let bench: Bench = rt.attach("bench")?;
    for (from, to) in
        [("bench/motion", "eye/motion"), ("bench/controller", "eye/controller"), ("eye/mounts", "bench/mounts")]
    {
        rt.connect(from, to)?;
    }
    // A body 5 m up, facing north: one mount, 10 m south of it, with the motion's time.
    bench.motion.send(Motion { time: 2.0, position: [0.0, 0.0, -5.0], ..Motion::ORIGIN })?;
    let mounts = next(|| Ok(bench.mounts.recv()?.map(|mounts| *mounts)))?;
    assert_eq!(mounts.count, 1);
    let camera = mounts.mount[0];
    assert!((camera.position[0] + 10.0).abs() < 1e-9 && (camera.position[2] + 5.0).abs() < 1e-9, "{camera:?}");
    assert_eq!(camera.time, 2.0);
    // One setting changed, the rest as they were: 3 m away now, still level with it.
    rt.change_params("eye", json!({ "distance": 3.0 }))?;
    bench.motion.send(Motion { time: 2.1, position: [0.0, 0.0, -5.0], ..Motion::ORIGIN })?;
    let camera = next(|| Ok(bench.mounts.recv()?.map(|mounts| mounts.mount[0])))?;
    assert!((camera.position[0] + 3.0).abs() < 1e-9 && (camera.position[2] + 5.0).abs() < 1e-9, "{camera:?}");
    // Settings that put it nowhere are refused, and the old ones kept.
    assert!(rt.change_params("eye", json!({ "distance": -1.0 })).is_err());
    // A controller's stick, held right, takes it round the body from one motion to the next: a
    // tenth of a second's worth at most, 0.15 rad at 1.5 rad/s, which is 0.45 m of its 3 m.
    let right = XboxState { right_x: 32767, connected: true, ..XboxState::default() };
    bench.controller.send(right)?;
    std::thread::sleep(Duration::from_millis(50));
    bench.motion.send(Motion { time: 3.1, position: [0.0, 0.0, -5.0], ..Motion::ORIGIN })?;
    let camera = next(|| Ok(bench.mounts.recv()?.map(|mounts| mounts.mount[0])))?;
    assert!((camera.position[1].abs() - 3.0 * 0.15f64.sin()).abs() < 1e-6, "it has gone round: {camera:?}");
    Ok(())
}

#[test]
fn a_shown_sends_a_list_of_one_body_for_each_motion() -> triq::Result {
    let rt = Runtime::builder(&format!("shown{}", std::process::id())).start()?;
    triq_algorithm_viewpoints::offer(&rt)?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == SHOWN));
    rt.spawn_kind(SHOWN, "ghost", Placement::Dedicated, json!({ "name": "alpha as it takes itself to be" }))?;
    let bench: Bench = rt.attach("bench")?;
    rt.connect("bench/motion", "ghost/motion")?;
    rt.connect("ghost/bodies", "bench/bodies")?;
    bench.motion.send(Motion { time: 4.0, position: [1.0, 2.0, -3.0], ..Motion::ORIGIN })?;
    let (list, world) = next(|| Ok(bench.bodies.recv()?.map(|list| (list.to_vec(), *list.header()))))?;
    assert_eq!((list.len(), world.time), (1, 4.0));
    assert_eq!(
        (list[0].name(), list[0].shape, list[0].position),
        ("alpha as it takes itself to be", shapes::MULTIROTOR, [1.0, 2.0, -3.0])
    );
    Ok(())
}
