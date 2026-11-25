//! Quadcopters started in the air, over triq, in rapier's world. A quadcopter's body hangs where
//! it starts until its stack first drives it (`triq-physics-rapier`'s `hangs`): put in the air, it
//! stays there, and its stack, told nothing of it, takes its weight when it has something to fly.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use triq_message_types::phases::{FLYING, HOLDING, LANDED};
use triq_stack_quadcopter::{BodySettings, Quadcopter, runtime};

/// Within this of where it holds: the flights' 5 cm.
const HELD: f64 = 0.05;

/// A leg of some metres and its hold, with room: a minute of world time.
const FLIGHT_SECONDS: f64 = 60.0;

#[test]
fn moved_into_the_air_a_quadcopter_hangs_there_and_flies_its_mission_from_there() -> triq::Result {
    let runtime = runtime(&unique("moved"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn("alpha")?;
    assert!(test.until(1.0, |heard| heard.state.contains_key("alpha"))?);
    // Put 20 m up, as a person does: its body hangs there, still, and its stack sends nothing.
    runtime.change_params("alpha.body", json!({ "position": [0.0, 0.0, -20.0] }))?;
    test.until(2.0, |_| false)?;
    let hung = test.heard.state["alpha"];
    assert_eq!((hung.position, hung.velocity), ([0.0, 0.0, -20.0], [0.0; 3]));
    assert_eq!(test.heard.wrench.get("alpha"), None);
    // Given a mission, its stack takes its weight where it hangs and flies from there: it is as
    // high as the height it takes off to, so it does not take off. Let go as its rotors come up
    // to speed, it sinks no more than a few centimetres.
    let there = [5.0, 0.0, -20.0];
    test.mission("alpha", json!([{ "position": there }]))?;
    let mut lowest = f64::INFINITY;
    let flown = test.until(FLIGHT_SECONDS, |heard| {
        lowest = lowest.min(-heard.state["alpha"].position[2]);
        heard.in_phase("alpha", HOLDING, 0) && heard.off("alpha", there) < HELD
    })?;
    assert!(flown, "{:?}, {:?}", test.heard.state.get("alpha"), test.heard.phases.get("alpha"));
    assert!(lowest > 19.9, "let go, it sank to {lowest} m");
    assert_eq!(test.heard.phases["alpha"], [(FLYING, 0), (HOLDING, 0)]);
    // Told to land, it comes down the 20 m, lands, and its rotors stop.
    runtime.change_params("alpha.manager", json!({ "action": "land" }))?;
    assert!(test.until(120.0, |heard| heard.in_phase("alpha", LANDED, -1))?, "{:?}", test.heard.phases.get("alpha"));
    test.until(2.0, |_| false)?;
    assert!(test.heard.off("alpha", [5.0, 0.0, -0.1]) < HELD, "{:?}", test.heard.state["alpha"]);
    assert!(test.world.time() - test.heard.wrench["alpha"] > 1.5, "its stack went quiet");
    Ok(())
}

#[test]
fn a_kind_made_in_the_air_finds_itself_hanging_there_and_flies_on_its_estimate() -> triq::Result {
    let runtime = runtime(&unique("aloft"))?;
    let mut test = Test::new(&runtime)?;
    // A kind of the program's own, as its README shows one registered: the same quadcopter, its
    // body 20 m up.
    let quadcopter = Quadcopter::default();
    let aloft =
        Quadcopter { body: BodySettings { position: [0.0, 0.0, -20.0], ..quadcopter.body.clone() }, ..quadcopter };
    runtime.register_group("quadcopter_aloft", aloft.on_estimate()?)?;
    test.spawn_on_estimate_as("quadcopter_aloft", "alpha")?;
    // It finds itself as one standing does, a second after it is made: hanging, it feels its
    // weight carried. Meanwhile it has not moved, and nothing has been sent to its rotors.
    assert!(test.until(3.0, |heard| heard.estimate.contains_key("alpha"))?, "{:?}", test.heard.status.get("alpha"));
    test.until(1.0, |_| false)?;
    let hung = test.heard.state["alpha"];
    assert_eq!((hung.position, hung.velocity), ([0.0, 0.0, -20.0], [0.0; 3]));
    assert_eq!(test.heard.wrench.get("alpha"), None);
    // Its estimate has it where its sensors do: within the margin of its height, and the
    // receiver's error across.
    let margin = aloft_margin();
    let estimate = test.heard.estimate["alpha"];
    assert!((estimate.position[2] + 20.0).abs() < margin, "{estimate:?}");
    // Given a waypoint 5 m north of where its estimate has it, at the height its estimate has it,
    // it flies there on its estimate and holds; let go, the truth sinks no more than centimetres,
    // and moves as far as its estimate was told to: 5 m.
    let there = [estimate.position[0] + 5.0, estimate.position[1], estimate.position[2]];
    test.mission("alpha", json!([{ "position": there }]))?;
    let mut lowest = f64::INFINITY;
    let held = test.until(FLIGHT_SECONDS, |heard| {
        lowest = lowest.min(-heard.state["alpha"].position[2]);
        heard.in_phase("alpha", HOLDING, 0) && heard.estimate_off("alpha", there) < 0.4
    })?;
    assert!(held, "{:?}, {:?}", test.heard.estimate.get("alpha"), test.heard.phases.get("alpha"));
    assert!(lowest > 19.0, "let go, it sank to {lowest} m");
    assert!(test.heard.off("alpha", [5.0, 0.0, -20.0]) < 1.5, "{:?}", test.heard.state["alpha"]);
    Ok(())
}

/// How far a quadcopter's estimate of its height may be off: its margin, 11.32 m.
fn aloft_margin() -> f64 {
    Quadcopter::default().height_margin().expect("the default sensors give a margin")
}
