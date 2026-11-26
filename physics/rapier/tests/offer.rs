//! A world on a runtime the program made: the kinds it offers, its own `world` node, and what a
//! body of each kind sends.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use triq::prelude::*;
use triq_message_types::{Mounts, shapes};
use triq_physics_rapier::{
    DOUBLE_INTEGRATOR, FIXED_WING, MULTIROTOR, SINGLE_INTEGRATOR, UNICYCLE, WORLD, WorldSettings, offer,
};

/// A kind of node of some other crate, which the same program offers.
struct Other;

#[derive(Ports)]
struct Counter {
    count: Input<u64>,
}

impl Node for Other {
    type Ports = Counter;
    type Params = ();
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self)
    }
    fn run(&mut self, ports: &mut Counter) -> triq::Result {
        while ports.count.recv()?.is_some() {}
        Ok(())
    }
}

#[test]
fn a_world_offers_a_kind_for_each_model_beside_other_kinds_and_has_a_node_of_its_own() -> triq::Result {
    let runtime = Runtime::new(&unique("kinds"))?;
    runtime.register::<Other>("other")?;
    let _physics = offer(&runtime, WorldSettings::default())?;
    let inventory = runtime.inventory();
    let names = ["double_integrator", "fixed_wing", "multirotor", "other", "single_integrator", "unicycle"];
    assert_eq!(kinds(&inventory), names);
    let ours = [SINGLE_INTEGRATOR, DOUBLE_INTEGRATOR, UNICYCLE, MULTIROTOR, FIXED_WING];
    assert_eq!(ours, [names[4], names[0], names[5], names[2], names[1]]);
    // The program runs the bodies itself, in its world.
    assert!(inventory.factories.iter().filter(|factory| factory.kind != "other").all(|factory| factory.local));
    let world = node(&runtime, WORLD).expect("the world's own node");
    assert_eq!(world.outputs.iter().map(|output| output.port.name.as_str()).collect::<Vec<_>>(), ["bodies"]);
    Ok(())
}

#[test]
fn a_world_steps_from_once_to_ten_thousand_times_a_second_and_no_other_rate_is_taken() -> triq::Result {
    let runtime = Runtime::new(&unique("rate"))?;
    for rate_hz in [0.0, -400.0, f64::NAN, f64::INFINITY, 1e-20, 0.5, 10_001.0, 1e10] {
        let refused = offer(&runtime, WorldSettings { rate_hz, ..WorldSettings::default() });
        assert!(matches!(refused, Err(Error::Mismatch(ref why)) if why.contains("rate_hz")), "{rate_hz}");
    }
    for rate_hz in [1.0, 10_000.0] {
        let mut physics = offer(&runtime, WorldSettings { rate_hz, ..WorldSettings::default() })?;
        physics.step()?;
        assert_eq!(physics.time(), 1.0 / rate_hz);
    }
    let settings: WorldSettings = serde_json::from_value(json!({}))?;
    assert_eq!(settings.rate_hz, 400.0);
    assert!(serde_json::from_value::<WorldSettings>(json!({ "rate": 100.0 })).is_err());
    Ok(())
}

#[test]
fn a_world_goes_at_the_wall_clocks_pace_by_default_and_up_to_a_thousand_times_it() -> triq::Result {
    let runtime = Runtime::new(&unique("speed"))?;
    let settings: WorldSettings = serde_json::from_value(json!({}))?;
    assert_eq!(settings.speed, 1.0);
    let faster: WorldSettings = serde_json::from_value(json!({ "speed": 5 }))?;
    assert_eq!((faster.speed, faster.rate_hz), (5.0, 400.0));
    for speed in [0.0, -1.0, f64::NAN, f64::INFINITY, 1000.1] {
        let refused = offer(&runtime, WorldSettings { speed, ..WorldSettings::default() });
        assert!(matches!(refused, Err(Error::Mismatch(ref why)) if why.contains("speed")), "{speed}");
    }
    for speed in [0.01, 1000.0] {
        offer(&runtime, WorldSettings { speed, ..WorldSettings::default() })?;
    }
    Ok(())
}

#[test]
fn an_empty_world_lists_no_bodies_every_step_at_its_time() -> triq::Result {
    let runtime = Runtime::new(&unique("empty"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    for step in 1..=3 {
        assert_eq!(next_list(&mut physics, &bench), (f64::from(step) * DT, vec![]));
    }
    Ok(())
}

#[test]
fn a_body_of_each_kind_is_listed_with_its_shape_and_size() -> triq::Result {
    let runtime = Runtime::new(&unique("listed"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    for (kind, name) in
        [(SINGLE_INTEGRATOR, "one"), (DOUBLE_INTEGRATOR, "two"), (UNICYCLE, "rover"), (MULTIROTOR, "quad")]
    {
        runtime.spawn_kind(kind, name, Placement::Dedicated, json!(null))?;
    }
    let (_, list) = next_list(&mut physics, &bench);
    // The widths of the balls about their centres that hold them: a ball of 0.1 m radius, a box
    // 0.6 by 0.4 by 0.3 m, and one 0.74 by 0.74 by 0.2 m.
    let rover = (0.36f32 + 0.16 + 0.09).sqrt();
    let quad = (0.74f32 * 0.74 * 2.0 + 0.04).sqrt();
    let expected = [("one", shapes::BALL, 0.2), ("quad", shapes::MULTIROTOR, quad), ("rover", shapes::UNICYCLE, rover)];
    for (name, shape, size) in expected.into_iter().chain([("two", shapes::BALL, 0.2)]) {
        let body = listed(&list, name).unwrap_or_else(|| panic!("{name} is listed"));
        assert_eq!(body.shape, shape, "{name}");
        assert!((body.size - size).abs() < 1e-6, "{name} is {} m", body.size);
    }
    assert_eq!(list.len(), 4);
    Ok(())
}

#[test]
fn a_body_sends_its_state_and_its_mounts_every_step_at_the_worlds_time() -> triq::Result {
    let runtime = Runtime::new(&unique("sends"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(MULTIROTOR, "quad", Placement::Dedicated, json!({ "position": [0.0, 0.0, -10.0] }))?;
    listen(&runtime, "quad")?;
    // With its rotors still, all it feels as it falls is the drag of the air, ½ ρ C_d A v² of its
    // default 1.225 kg/m³, 2.05 and 0.04 m², over its 3.5 kg, at its speed when the step began.
    let drag = 0.5 * 1.225 * 2.05 * 0.04 / 3.5;
    let mut falling = 0.0;
    for step in 1..=50 {
        let state = next_state(&mut physics, &bench);
        // The time is the world's steps times its step, exactly.
        assert_eq!(state.time, f64::from(step) * DT);
        let felt = -drag * falling * falling;
        assert!((state.specific_force[2] - felt).abs() < 1e-9, "{:?} at {falling} m/s", state.specific_force);
        assert!((state.velocity[2] - falling - (9.81 + felt) * DT).abs() < 1e-12, "{:?}", state.velocity);
        falling = state.velocity[2];
        // With no mounts given, it has one at its centre of mass, which moves as it does.
        let mounts: Mounts = next_mounts(&bench);
        assert_eq!((mounts.count, mounts.get(0)), (1, Some(&state)));
    }
    Ok(())
}
