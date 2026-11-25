//! A body that hangs where it starts: gravity does not pull it until its model is first told
//! something, as if it hung from a hook that lets go when it is first driven. It is how a vehicle
//! is started in the air: it stays where it is put, feeling what a body standing there would,
//! until whatever flies it takes its weight.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use glam::DVec3;
use serde_json::json;
use triq::prelude::*;
use triq_message_types as wire;
use triq_physics_rapier::{MULTIROTOR, Physics, WorldSettings, offer};

/// A multirotor's weight, as the wrench that holds it up.
const WEIGHT: wire::Wrench = wire::Wrench { time: 0.0, force: [0.0, 0.0, -3.5 * 9.81], torque: [0.0; 3] };

/// A multirotor called `quad`, 50 m up, with `settings` besides, and the bench that drives and
/// hears it.
fn aloft(runtime: &Runtime, settings: serde_json::Value) -> triq::Result<Bench> {
    let bench = Bench::new(runtime)?;
    let mut all = json!({ "position": [0.0, 0.0, -50.0] });
    all.as_object_mut().unwrap().extend(settings.as_object().unwrap().clone());
    runtime.spawn_kind(MULTIROTOR, "quad", Placement::Dedicated, all)?;
    runtime.connect("bench/wrench", "quad/wrench")?;
    listen(runtime, "quad")?;
    Ok(bench)
}

/// How far `state` is from `place`, and how fast it goes.
fn off(state: &wire::Motion, place: [f64; 3]) -> (f64, f64) {
    (
        (DVec3::from_array(state.position) - DVec3::from_array(place)).length(),
        DVec3::from_array(state.velocity).length(),
    )
}

/// Step until it is heard `steps` times, and say how it moved last.
fn stepped(physics: &mut Physics, bench: &Bench, steps: u32) -> wire::Motion {
    (0..steps).map(|_| next_state(physics, bench)).last().expect("at least a step")
}

#[test]
fn a_multirotor_that_hangs_stays_where_it_starts_until_it_is_first_driven() -> triq::Result {
    let runtime = Runtime::new(&unique("hangs"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = aloft(&runtime, json!({ "hangs": true }))?;
    // A second with nothing told: it is where it was put, to the last bit, still, and it feels
    // what a body standing there would, its weight carried: 9.81 m/s² up.
    for _ in 0..400 {
        let state = next_state(&mut physics, &bench);
        assert_eq!((state.position, state.velocity), ([0.0, 0.0, -50.0], [0.0; 3]));
        assert!((DVec3::from_array(state.specific_force) - DVec3::new(0.0, 0.0, -9.81)).length() < 1e-9, "{state:?}");
    }
    // Told its weight, it is let go, and its rotors take it: they come up to speed in 0.02 s, in
    // which it comes to sink at some 9.81 × 0.02 = 0.2 m/s, and, told its weight and no more, it
    // goes on sinking so: a quarter of a metre in a second, where it would have fallen 4.9 m.
    let mut state = hover(&mut physics, &bench)?;
    for _ in 0..400 {
        state = hover(&mut physics, &bench)?;
    }
    let (away, speed) = off(&state, [0.0, 0.0, -50.0]);
    assert!(away < 0.5 && speed < 0.4 && state.position[2] > -50.0, "it sank a little, and no more: {state:?}");
    // Told nothing more, it falls once its timeout is over, as any body does: it hung only until
    // it was first driven.
    let state = stepped(&mut physics, &bench, 400);
    assert!(state.velocity[2] > 5.0, "{state:?}");
    Ok(())
}

/// Tell the multirotor its weight, step, and hear how it moves.
fn hover(physics: &mut Physics, bench: &Bench) -> triq::Result<wire::Motion> {
    bench.wrench.send(WEIGHT)?;
    Ok(next_state(physics, bench))
}

#[test]
fn a_multirotor_falls_from_where_it_starts_unless_it_is_told_to_hang() -> triq::Result {
    let runtime = Runtime::new(&unique("falls"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = aloft(&runtime, json!({}))?;
    // A second of falling: ½·9.81·1² = 4.9 m at 9.81 m/s, less what the air holds it back by, and
    // that is all it feels.
    let state = stepped(&mut physics, &bench, 400);
    assert!(state.position[2] + 50.0 > 4.0 && state.velocity[2] > 8.0, "{state:?}");
    assert!(DVec3::from_array(state.specific_force).length() < 2.0, "{state:?}");
    Ok(())
}

#[test]
fn a_new_start_hangs_it_again_and_settings_that_say_it_does_not_hang_let_it_go() -> triq::Result {
    let runtime = Runtime::new(&unique("rehangs"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = aloft(&runtime, json!({ "hangs": true }))?;
    // Driven for half a second and then left: it falls.
    for _ in 0..200 {
        hover(&mut physics, &bench)?;
    }
    let falling = stepped(&mut physics, &bench, 300);
    assert!(falling.velocity[2] > 1.0, "{falling:?}");
    // Put somewhere else, it hangs there, still, until it is driven again.
    runtime.change_params("quad", json!({ "position": [5.0, 0.0, -20.0] }))?;
    let state = stepped(&mut physics, &bench, 300);
    assert_eq!((state.position, state.velocity), ([5.0, 0.0, -20.0], [0.0; 3]));
    // Told that it does not hang, it is let go where it is.
    runtime.change_params("quad", json!({ "hangs": false }))?;
    let state = stepped(&mut physics, &bench, 400);
    assert!(state.position[2] > -20.0 + 4.0 && state.velocity[2] > 5.0, "{state:?}");
    Ok(())
}
