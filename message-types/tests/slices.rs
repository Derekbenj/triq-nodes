//! A list of messages sent as one: a world's bodies, and a mission's waypoints.
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{Body, Mission, Motion, Waypoint, World, shapes};

#[derive(Ports)]
struct Physics {
    bodies: Output<[Body], World>,
}

#[derive(Ports)]
struct Drawer {
    bodies: Input<[Body], World>,
}

#[derive(Ports)]
struct Planner {
    mission: Output<[Waypoint], Mission>,
}

#[derive(Ports)]
struct Manager {
    mission: Input<[Waypoint], Mission>,
}

/// The next message on `input`, with what came beside it. Panics if none comes within five seconds.
fn next<T: Copy + std::fmt::Debug + ZeroCopySend + Fields + 'static, H: triq::Header + Copy>(
    input: &Input<[T], H>,
) -> triq::Result<(Vec<T>, H)> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(sample) = input.recv()? {
            return Ok((sample.to_vec(), *sample.header()));
        }
        assert!(Instant::now() < deadline, "nothing arrived within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn a_world_sends_all_of_its_bodies_as_one_list_however_many_there_are() -> triq::Result {
    let rt = Runtime::new(&format!("bodies{}", std::process::id()))?;
    let (world, drawer): (Physics, Drawer) = (rt.attach("world")?, rt.attach("drawer")?);
    rt.connect("world/bodies", "drawer/bodies")?;

    let level = Motion::ORIGIN.attitude;
    let two = [
        Body::new("q1.body", shapes::MULTIROTOR, 0.5, [0.0, 0.0, -2.0], level),
        Body::new("rover", shapes::UNICYCLE, 0.4, [3.0, 1.0, 0.0], [0.0, 0.0, 0.5_f64.sqrt(), 0.5_f64.sqrt()]),
    ];
    world.bodies.send_slice_with(&two, World { time: 0.25 })?;
    assert_eq!(next(&drawer.bodies)?, (two.to_vec(), World { time: 0.25 }));

    // The last body is removed: the list that says so is an empty one, and it arrives as any other.
    world.bodies.send_slice_with(&[], World { time: 0.5 })?;
    assert_eq!(next(&drawer.bodies)?, (vec![], World { time: 0.5 }));

    // A list written where it will be sent from, as a world with many bodies would.
    let mut list = world.bodies.loan(3)?;
    for (index, body) in list.iter_mut().enumerate() {
        *body = Body::new(&format!("b{index}"), shapes::BALL, 0.2, [index as f64, 0.0, 0.0], level);
    }
    *list.header_mut() = World { time: 0.75 };
    list.send()?;
    let names: Vec<String> = next(&drawer.bodies)?.0.iter().map(|body| body.name().to_owned()).collect();
    assert_eq!(names, ["b0", "b1", "b2"]);
    Ok(())
}

#[test]
fn a_mission_is_its_waypoints_with_its_revision_beside_them() -> triq::Result {
    let rt = Runtime::new(&format!("mission{}", std::process::id()))?;
    let (planner, manager): (Planner, Manager) = (rt.attach("planner")?, rt.attach("manager")?);
    rt.connect("planner/mission", "manager/mission")?;

    let waypoints = [
        Waypoint { position: [0.0, 0.0, -2.0], yaw: 0.0, speed: 1.0, hold_seconds: 2.0, hold_forever: false },
        Waypoint { position: [5.0, 0.0, -2.0], yaw: 1.5, speed: 2.0, hold_seconds: 0.0, hold_forever: true },
    ];
    planner.mission.send_slice_with(&waypoints, Mission { revision: 7, repeat: true })?;
    let (heard, mission) = next(&manager.mission)?;
    assert_eq!(heard, waypoints);
    assert_eq!(mission, Mission { revision: 7, repeat: true });

    // A list with nothing in it is sent and heard as any other. What it means is the hearer's to
    // say: a path manager refuses a mission with no waypoints, and goes on with the one it has.
    planner.mission.send_slice_with(&[], Mission { revision: 8, repeat: false })?;
    assert_eq!(next(&manager.mission)?, (vec![], Mission { revision: 8, repeat: false }));
    Ok(())
}
