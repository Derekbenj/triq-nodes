//! Quadcopters of the kinds `quadcopter_truth` and `quadcopter` flown over triq, in a world the
//! test steps. Each step waits until every quadcopter that answered the step before has answered
//! it (`tests/support/bench.rs`), so that a flight does not hang on how busy the machine is. What
//! a flight does is proven in `tests/flights.rs`; these show that each kind, made and wired as it
//! is, flies in rapier's world, lands on its ground, and that quadcopters do not hear each other.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use triq_message_types::phases::{HOLDING, LANDED, TAKING_OFF};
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
    // As the README tells it: the action changed, and every other setting as it was.
    runtime.change_params("alpha.manager", json!({ "action": "land" }))?;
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
    // The follower, which has pressed it onto the ground since it touched, sees the ground carry it
    // and lets go as soon as it hears it has landed, and the cascade after it. Where the manager,
    // the follower and the cascade each answer an estimate before the next comes, its last wrench
    // answers the estimate before `LANDED`'s; where each hears a step late, `LANDED`'s or one of
    // the two after it. The plain flights hold that to the step. Over triq it is as the machine
    // runs them, and a node it holds back hears some steps later: within a tenth of a second.
    let quiet = test.heard.wrench["alpha"] - landed;
    println!("it touched down {:?}, and its last wrench was {quiet} s after it landed", test.heard.touchdowns);
    assert!((-1.5 * DT..=0.1).contains(&quiet), "its last wrench was {quiet} s after it landed");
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

/// On its estimate a quadcopter takes off to 9.09 m above where it stood, at 0.5 m/s: some 34 s.
/// It holds 1 s, flies to its waypoint, and is still at it some 10 s later. Two minutes of world
/// time is more than that.
const ON_ESTIMATE_SECONDS: f64 = 120.0;

/// How far its estimate may be from where it holds: three deviations of what the estimate's
/// wander leaves, and 5 cm (`tests/flights.rs`, `STAYED`).
const STAYED: f64 = 0.4;

/// How far the truth may be from where it holds: three deviations of the receiver's slow error
/// north and east, and of how far its height moves in two minutes from where it stood, 0.83 m,
/// √(2·(3 × 1.5575)² + (3 × 0.83)²) = 7.06 m, and `STAYED`.
const SENSED: f64 = 7.5;

/// A place at the least height a quadcopter on its estimate flies at, 7.59 m.
fn at_the_least_height(north: f64, east: f64) -> [f64; 3] {
    let least = Quadcopter::default().manager_on_estimate().expect("the default sensors give a margin").min_height;
    [north, east, -least]
}

#[test]
fn on_its_estimate_one_finds_itself_takes_off_and_holds_where_its_sensors_put_it() -> triq::Result {
    let runtime = runtime(&unique("estimated"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn_on_estimate("alpha")?;
    // Its estimator finds itself a second after its first readings when they come in order, as
    // the plain flights have them, and a fix or so later when a busy machine holds one back past
    // the IMU's reading after it, which the estimator then refuses. Three seconds of world time is
    // some twenty fixes more. Until then it sends a status for every reading, which says it has
    // not, and nothing flies.
    assert!(test.until(3.0, |heard| heard.estimate.contains_key("alpha"))?, "{:?}", test.heard.status.get("alpha"));
    let found = test.heard.estimate["alpha"].time - test.heard.first["alpha"].time;
    println!("it found itself {found:.3} s after its first readings");
    assert!(test.heard.status["alpha"].located);
    assert_eq!(test.heard.wrench.get("alpha"), None);
    let here = at_the_least_height(5.0, 3.0);
    test.mission("alpha", json!([{ "position": here }]))?;
    let held = |heard: &bench::Heard| heard.in_phase("alpha", HOLDING, 0) && heard.estimate_off("alpha", here) < STAYED;
    assert!(
        test.until(ON_ESTIMATE_SECONDS, held)?,
        "{:?}, {:?}",
        test.heard.estimate.get("alpha"),
        test.heard.phases.get("alpha")
    );
    // Five seconds on it holds there, by its estimate; the truth is where its sensors put it,
    // north and east, and as high as it was asked, give or take how far its estimate has moved.
    test.until(5.0, |_| false)?;
    let (estimated, truly) = (test.heard.estimate_off("alpha", here), test.heard.off("alpha", here));
    println!("five seconds into its hold, its estimate {estimated:.3} m and the truth {truly:.3} m from its waypoint");
    assert!(
        estimated < STAYED && truly < SENSED,
        "{:?}, {:?}",
        test.heard.estimate["alpha"],
        test.heard.state["alpha"]
    );
    // What it refused depends on how busy the machine was: it is said, not promised.
    let status = test.heard.status["alpha"];
    let refused = [status.rejected_gnss, status.rejected_barometer, status.rejected_magnetometer];
    println!("its estimator refused {refused:?} fixes, pressures and fields");
    assert!(status.located, "{status:?}");
    Ok(())
}

#[test]
fn one_of_each_kind_in_one_world_do_not_hear_each_other() -> triq::Result {
    let runtime = runtime(&unique("each"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn("alpha")?;
    test.spawn_on_estimate("bravo")?;
    // The one on its estimate finds itself within 3 s, as above.
    assert!(test.until(3.0, |heard| heard.estimate.contains_key("bravo") && heard.state.len() == 2)?);
    let alpha = test.heard.first["alpha"];
    // The one on its estimate is given a mission: it takes off, and the other stands unmoved,
    // sending nothing.
    let there = at_the_least_height(4.0, 4.0);
    test.mission("bravo", json!([{ "position": there }]))?;
    assert!(test.until(5.0, |heard| heard.in_phase("bravo", TAKING_OFF, -1))?, "{:?}", test.heard.phases.get("bravo"));
    let held =
        |heard: &bench::Heard| heard.in_phase("bravo", HOLDING, 0) && heard.estimate_off("bravo", there) < STAYED;
    assert!(
        test.until(ON_ESTIMATE_SECONDS, held)?,
        "{:?}, {:?}",
        test.heard.estimate.get("bravo"),
        test.heard.phases.get("bravo")
    );
    assert!(test.heard.off("alpha", alpha.position) < 1e-6, "{:?}", test.heard.state["alpha"]);
    assert_eq!(test.heard.wrench.get("alpha"), None);
    // The one on the truth is given one: it flies to it, and the other holds where it was sent.
    let here = [-3.0, -3.0, -3.0];
    test.mission("alpha", json!([{ "position": here }]))?;
    let flown = |heard: &bench::Heard| heard.in_phase("alpha", HOLDING, 0) && heard.off("alpha", here) < HELD;
    assert!(
        test.until(FLIGHT_SECONDS, flown)?,
        "{:?}, {:?}",
        test.heard.state.get("alpha"),
        test.heard.phases.get("alpha")
    );
    assert!(test.heard.in_phase("bravo", HOLDING, 0) && test.heard.estimate_off("bravo", there) < STAYED);
    assert!(test.heard.listed("alpha.body").is_some() && test.heard.listed("bravo.body").is_some());
    Ok(())
}

/// On its estimate a landing comes down from 7.59 m above where it stood to 7.59 m under it, at
/// no more than 0.4 m/s: a quintic leg of 15.17 m, 71.1 s. It has landed a second after its
/// reference is under the ground and it has stood still: half way, 36 s, give or take how far its
/// estimate's height has moved since it stood. 90 s of world time is more than the whole leg.
const LANDING_SECONDS: f64 = 90.0;

#[test]
fn on_its_estimate_one_told_to_land_lands_and_its_rotors_stop() -> triq::Result {
    let runtime = runtime(&unique("estimated_land"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn_on_estimate("alpha")?;
    assert!(test.until(3.0, |heard| heard.estimate.contains_key("alpha"))?, "{:?}", test.heard.status.get("alpha"));
    let here = at_the_least_height(2.0, 0.0);
    test.mission("alpha", json!([{ "position": here }]))?;
    let held = |heard: &bench::Heard| heard.in_phase("alpha", HOLDING, 0) && heard.estimate_off("alpha", here) < STAYED;
    assert!(test.until(ON_ESTIMATE_SECONDS, held)?, "{:?}", test.heard.phases.get("alpha"));
    // As the README tells it: the action changed, and every other setting, its heights among them,
    // as it was.
    runtime.change_params("alpha.manager", json!({ "action": "land" }))?;
    let landed = |heard: &bench::Heard| heard.in_phase("alpha", LANDED, -1);
    assert!(
        test.until(LANDING_SECONDS, landed)?,
        "{:?}, {:?}",
        test.heard.state.get("alpha"),
        test.heard.phases.get("alpha")
    );
    let landed = test.heard.navigation["alpha"].time;
    test.until(3.0, |_| false)?;
    // It had touched down before it landed, and it rests on the ground. The follower lets go once
    // it sees the ground carry it, at once, or within a second where its reference came under it
    // only at the end of its leg; over triq a step or two later. Then the cascade sends nothing,
    // and the body, hearing no wrench for its 0.25 s, stops its rotors.
    let touched = test.heard.touchdowns.get("alpha").and_then(|touchdowns| touchdowns.last()).map(|(time, _)| *time);
    assert!(touched.is_some_and(|touched| touched < landed), "touched down {touched:?}, landed at {landed} s");
    let quiet = test.heard.wrench["alpha"] - landed;
    println!(
        "it touched down {:?}, landed at {landed} s, and its last wrench was {quiet} s after",
        test.heard.touchdowns
    );
    assert!((-1.5 * DT..=1.0 + 0.1).contains(&quiet), "its last wrench was {quiet} s after it landed");
    assert!(test.world.time() - test.heard.wrench["alpha"] > 1.5, "it was quiet only since then");
    let body = test.heard.state["alpha"];
    let speed = body.velocity.iter().map(|along| along * along).sum::<f64>().sqrt();
    assert!(speed < 1e-3 && (body.position[2] + 0.1).abs() < 0.002, "{body:?}");
    assert!(test.heard.in_phase("alpha", LANDED, -1), "{:?}", test.heard.navigation["alpha"]);
    Ok(())
}
