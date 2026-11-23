//! A body as a member of a group of nodes that another part of the program registers on the
//! same runtime, wired to the other members.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use triq::Group;
use triq::prelude::*;
use triq_message_types as wire;
use triq_physics_rapier::{SINGLE_INTEGRATOR, WorldSettings, offer};

/// A pilot that, whenever it hears how its body moves, tells it to go north at 1 m/s.
struct Pilot;

#[derive(Ports)]
struct PilotPorts {
    state: Input<wire::Motion>,
    velocity: Output<wire::Velocity>,
}

impl Node for Pilot {
    type Ports = PilotPorts;
    type Params = ();
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self)
    }
    fn run(&mut self, ports: &mut PilotPorts) -> triq::Result {
        while let Some(state) = ports.state.recv()? {
            ports.velocity.send(wire::Velocity { time: state.time, linear: [1.0, 0.0, 0.0], angular: [0.0; 3] })?;
        }
        Ok(())
    }
}

#[test]
fn bodies_in_two_groups_with_their_pilots_are_two_bodies_flown_in_one_world() -> triq::Result {
    let runtime = Runtime::new(&unique("groups"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    runtime.register::<Pilot>("pilot")?;
    // Both ask to start at one place, as two vehicles of one kind must.
    let vehicle = Group::new()
        .spawn(SINGLE_INTEGRATOR, "body", Placement::Dedicated, json!({ "position": [0.0, 0.0, -1.0] }))
        .spawn("pilot", "pilot", Placement::Dedicated, json!(null))
        .connect("body/state", "pilot/state")
        .connect("pilot/velocity", "body/velocity");
    runtime.register_group("vehicle", vehicle)?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind("vehicle", "a", Placement::Dedicated, json!(null))?;
    runtime.spawn_kind("vehicle", "b", Placement::Dedicated, json!(null))?;
    assert_eq!(node(&runtime, "a.body").map(|body| body.group), Some("a".to_owned()));
    let mut seen = Vec::new();
    let flown = step_until(&mut physics, || {
        if let Some((_, list)) = bench.lists().pop() {
            seen = list;
        }
        let north = |name: &str| listed(&seen, name).map_or(0.0, |body| body.position[0]);
        north("a.body") > 0.5 && north("b.body") > 0.5
    });
    assert!(flown, "both fly north on what their pilots tell them: {seen:?}");
    let (a, b) = (listed(&seen, "a.body").expect("a"), listed(&seen, "b.body").expect("b"));
    // Side by side: one started a ball's width, 0.2 m, east of the other.
    assert!((a.position[1] - b.position[1]).abs() >= 0.2, "{a:?} and {b:?}");
    Ok(())
}
