//! Quadcopters of the kind `quadcopter_truth` flown over triq, in a world the test steps. Each
//! step waits until every quadcopter that answered the step before has answered it
//! (`tests/support/bench.rs`), so that a flight does not hang on how busy the machine is. What
//! a flight does is proven in `tests/flights.rs`; these show that the kind, made and wired as it
//! is, flies in rapier's world, lands on its ground, and that quadcopters do not hear each other.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use triq_message_types::phases::{HOLDING, LANDED};
use triq_stack_quadcopter::{Quadcopter, runtime};

/// Within this of where it holds: the flights' 5 cm.
const HELD: f64 = 0.05;

/// A step of the world, 400 a second.
const DT: f64 = 1.0 / 400.0;

/// Wherever it flies from, a quadcopter given one waypoint climbs 1.9 m in 7.1 s, holds 1 s, and
/// flies to it in some 3 s; it is within 5 cm of it some 4 s after that. A minute of world time
/// is four times that.
const FLIGHT_SECONDS: f64 = 60.0;

#[test]
fn two_quadcopters_stand_apart_and_each_flies_to_its_own_waypoint_unheard_by_the_other() -> triq::Result {
    let runtime = runtime(&unique("two"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn("alpha")?;
    test.spawn("bravo")?;
    assert!(test.until(1.0, |heard| heard.state.len() == 2)?, "{:?}", test.heard.state);
    // Asked for one place, the second starts east of the first by its size, the width of the ball
    // about its box of 0.74 by 0.74 by 0.2 m: 2·√(0.37² + 0.37² + 0.1²) = 1.0655 m. Each rests
    // its centre 0.1 m up, but for what rapier's contact moves it in its first steps: 7 nm.
    let (alpha, bravo) = (test.heard.first["alpha"], test.heard.first["bravo"]);
    assert!(test.heard.off("alpha", [0.0, 0.0, -0.1]) < 1e-6, "{alpha:?}");
    assert!(test.heard.off("bravo", [0.0, 1.0655, -0.1]) < 1e-4, "{bravo:?}");
    assert!(test.heard.listed("alpha.body").is_some() && test.heard.listed("bravo.body").is_some());

    let (here, there) = ([4.0, -2.0, -3.0], [4.0, 3.0, -2.0]);
    test.mission("alpha", json!([{ "position": here }]))?;
    let flown =
        test.until(FLIGHT_SECONDS, |heard| heard.in_phase("alpha", HOLDING, 0) && heard.off("alpha", here) < HELD)?;
    assert!(flown, "alpha: {:?}, {:?}", test.heard.state.get("alpha"), test.heard.phases.get("alpha"));
    // Meanwhile the other has not moved, and its stack has sent nothing.
    assert!(test.heard.off("bravo", bravo.position) < 1e-6, "{:?}", test.heard.state["bravo"]);
    assert_eq!(test.heard.wrench.get("bravo"), None);

    test.mission("bravo", json!([{ "position": there }]))?;
    let flown =
        test.until(FLIGHT_SECONDS, |heard| heard.in_phase("bravo", HOLDING, 0) && heard.off("bravo", there) < HELD)?;
    assert!(flown, "bravo: {:?}, {:?}", test.heard.state.get("bravo"), test.heard.phases.get("bravo"));
    // Three seconds on, both hold where they were sent, and both are in the world's list.
    test.until(3.0, |_| false)?;
    assert!(test.heard.off("alpha", here) < HELD, "{:?}", test.heard.state["alpha"]);
    assert!(test.heard.off("bravo", there) < HELD, "{:?}", test.heard.state["bravo"]);
    assert!(test.heard.listed("alpha.body").is_some() && test.heard.listed("bravo.body").is_some());
    Ok(())
}

#[test]
fn one_told_to_land_comes_down_on_the_ground_and_its_stack_goes_quiet() -> triq::Result {
    let runtime = runtime(&unique("land"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn("alpha")?;
    let here = [2.0, 0.0, -2.0];
    test.mission("alpha", json!([{ "position": here }]))?;
    let flown =
        test.until(FLIGHT_SECONDS, |heard| heard.in_phase("alpha", HOLDING, 0) && heard.off("alpha", here) < HELD)?;
    assert!(flown, "{:?}, {:?}", test.heard.state.get("alpha"), test.heard.phases.get("alpha"));
    // As the README tells it, with every other setting of the manager its default.
    runtime.set_params("alpha.manager", json!({ "action": "land" }))?;
    // From 2 m up to 0.5 m below the ground at 0.4 m/s is 2.5 m in 11.72 s; it has landed a
    // second after its reference reaches the ground.
    assert!(test.until(30.0, |heard| heard.in_phase("alpha", LANDED, -1))?, "{:?}", test.heard.phases.get("alpha"));
    let landed = test.heard.navigation["alpha"].time;
    test.until(3.0, |_| false)?;

    // Its centre rests 0.1 m up, which its reference passes where s = 1.9/2.5 of its quintic, at
    // u = 0.647 of its time, going 30u²(1 - u)²·2.5/11.72 = 0.334 m/s: on rapier's ground as in
    // the plain flights, it is stopped there within a step.
    let Some(&(_, speed)) = test.heard.touchdowns.get("alpha").and_then(|touchdowns| touchdowns.first()) else {
        panic!("it was never heard coming within 1 mm of resting from 2 mm above: {:?}", test.heard.state["alpha"]);
    };
    assert!((speed - 0.334).abs() < 0.02, "it touched down at {speed} m/s: {:?}", test.heard.touchdowns);
    // The follower follows its last trajectory for its 0.5 s, and the cascade the last command
    // for its 0.5 s more; over triq each hears a step late.
    let quiet = test.heard.wrench["alpha"] - landed;
    println!("it touched down {:?}, and its last wrench was {quiet} s after it landed", test.heard.touchdowns);
    assert!((quiet - 1.0).abs() < 0.1, "its last wrench was {quiet} s after it landed");
    let body = test.heard.state["alpha"];
    let speed = body.velocity.iter().map(|along| along * along).sum::<f64>().sqrt();
    assert!(speed < 1e-3 && test.heard.off("alpha", [2.0, 0.0, -0.1]) < HELD, "{body:?}");
    assert!(test.world.time() - test.heard.wrench["alpha"] > 1.5 - DT, "it was quiet only since then");
    Ok(())
}

#[test]
fn one_removed_is_gone_from_the_world_and_its_nodes_are_gone() -> triq::Result {
    let runtime = runtime(&unique("remove"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn("alpha")?;
    test.spawn("bravo")?;
    test.step()?;
    assert!(test.heard.listed("alpha.body").is_some() && test.heard.listed("bravo.body").is_some());
    // triq removes a node at a time: a quadcopter is removed by removing each of its nodes.
    let members = Quadcopter::default().on_truth()?.nodes;
    for member in &members {
        runtime.remove(&format!("bravo.{}", member.name))?;
    }
    test.step()?;
    assert_eq!(named(&runtime, "bravo."), Vec::<String>::new());
    assert!(test.heard.listed("bravo.body").is_none(), "{:?}", test.heard.bodies);
    assert!(test.heard.listed("alpha.body").is_some(), "{:?}", test.heard.bodies);
    assert_eq!(named(&runtime, "alpha.").len(), members.len());
    Ok(())
}
