//! The kinds `quadcopter_truth` and `quadcopter` on a runtime of the test's, offered by the
//! library's own `offer`: what each is made of, how it is wired, where its nodes run, and the
//! names it takes.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use triq::PoolInfo;
use triq::prelude::*;
use triq_algorithm_controllers::{CASCADE, CascadeSettings, FollowerSettings, TRAJECTORY_FOLLOWER};
use triq_algorithm_estimators::{GPS_HEIGHT, ROSCOPTER};
use triq_algorithm_path_managers::{MANAGER, RouteSettings};
use triq_algorithm_path_planners::{PLANNER, PlannerSettings};
use triq_algorithm_sensors::{
    BAROMETER, BarometerSettings, GNSS, GnssSettings, IMU, ImuSettings, MAGNETOMETER, MagnetometerSettings,
};
use triq_physics_rapier::{MULTIROTOR, WorldSettings};
use triq_stack_quadcopter::{
    BodySettings, POOL, QUADCOPTER, QUADCOPTER_TRUTH, Quadcopter, longest_name, offer, runtime,
};

/// What a person types to make a quadcopter, and the pool its stack runs in: named here as they
/// are typed, so that a name changed in the library is a test that fails.
const KIND: &str = "quadcopter_truth";
const ON_ESTIMATE: &str = "quadcopter";
const STACK: &str = "stack";

#[test]
fn the_kind_and_the_pool_are_called_what_a_person_types_and_the_pool_has_four_threads() -> triq::Result {
    assert_eq!((QUADCOPTER_TRUTH, POOL), (KIND, STACK));
    let runtime = runtime(&unique("named"))?;
    let _world = offer(&runtime, WorldSettings::default())?;
    // Four, each node keeping one: as many as a quadcopter has nodes that the runtime runs, so
    // that a quadcopter's planner, manager, follower and cascade answer its body together. The
    // flights here do not hang on it, as they wait for every answer: what the answers take on
    // one, two and four threads is in the README, from `--example cost`.
    let stack = PoolInfo { name: STACK.into(), threads: 4, shared: false, polling: false };
    assert!(runtime.inventory().pools.contains(&stack), "{:?}", runtime.inventory().pools);
    Ok(())
}

#[test]
fn the_kind_is_offered_and_one_made_is_its_five_nodes_in_its_group_wired_as_the_stack_and_run_in_the_pool()
-> triq::Result {
    let runtime = runtime(&unique("made"))?;
    let _world = offer(&runtime, WorldSettings::default())?;
    let factories = runtime.inventory().factories;
    let kinds: Vec<&str> = factories.iter().map(|factory| factory.kind.as_str()).collect();
    // With the kinds a quadcopter is made of, the two that say where to look from: a camera that
    // follows one, and one drawn where its estimate is.
    for kind in [KIND, MULTIROTOR, PLANNER, MANAGER, TRAJECTORY_FOLLOWER, CASCADE, "chase", "shown"] {
        assert!(kinds.contains(&kind), "{kind} is not among {kinds:?}");
    }
    runtime.spawn_kind(KIND, "alpha", Placement::Dedicated, json!(null))?;
    let nodes = named(&runtime, "alpha.");
    assert_eq!(nodes, ["alpha.body", "alpha.cascade", "alpha.follower", "alpha.manager", "alpha.planner"]);

    // Each input of each of its nodes, and the outputs it hears.
    let mut heard: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for name in &nodes {
        let info = node(&runtime, name).expect("the node is there");
        assert_eq!(info.group, "alpha", "{name}");
        // The body is the world's to run, on the program's own thread; the rest run in the pool.
        let placement = if name == "alpha.body" { None } else { Some(Placement::pool(STACK)) };
        assert_eq!(info.placement, placement, "{name}");
        for input in info.inputs {
            let sources = input.sources.into_iter().map(|source| source.output).collect();
            heard.insert(format!("{name}/{}", input.port.name), sources);
        }
    }
    let from = |output: &str| vec![format!("{}/alpha.{output}", runtime.name())];
    let wired = BTreeMap::from([
        ("alpha.body/rotors".to_owned(), vec![]),
        ("alpha.body/wrench".to_owned(), from("cascade/wrench")),
        ("alpha.cascade/command".to_owned(), from("follower/command")),
        ("alpha.cascade/estimate".to_owned(), from("body/state")),
        ("alpha.follower/estimate".to_owned(), from("body/state")),
        ("alpha.follower/trajectory".to_owned(), from("manager/trajectory")),
        ("alpha.manager/estimate".to_owned(), from("body/state")),
        ("alpha.manager/mission".to_owned(), from("planner/mission")),
    ]);
    assert_eq!(heard, wired);
    Ok(())
}

#[test]
fn each_node_of_a_quadcopter_has_the_settings_its_group_gives_it() -> triq::Result {
    let runtime = runtime(&unique("settings"))?;
    let _world = offer(&runtime, WorldSettings::default())?;
    // The settings of the request are not used: each node has its group's.
    runtime.spawn_kind(KIND, "alpha", Placement::Dedicated, json!({ "ignored": true }))?;
    let shown = |member: &str| node(&runtime, &format!("alpha.{member}")).map(|info| info.params);
    // Each crate's default, but for the follower's drag, which is the reference multirotor's, and
    // the body, which hangs where it starts until its stack first drives it.
    let follower = FollowerSettings { induced_drag: 0.05, ..FollowerSettings::default() };
    let expected: [(&str, Value); 5] = [
        ("body", serde_json::to_value(BodySettings { hangs: true, ..BodySettings::default() })?),
        ("planner", serde_json::to_value(PlannerSettings::default())?),
        ("manager", serde_json::to_value(RouteSettings::default())?),
        ("follower", serde_json::to_value(follower)?),
        ("cascade", serde_json::to_value(CascadeSettings::default())?),
    ];
    for (member, settings) in expected {
        assert_eq!(shown(member), Some(settings), "{member}");
    }
    Ok(())
}

#[test]
fn a_name_one_longer_than_the_longest_is_refused_and_says_why() -> triq::Result {
    // triq's 32 characters for a node's whole name, less `.follower`.
    let longest_of_truth = longest_name(&Quadcopter::default().on_truth()?);
    assert_eq!(longest_of_truth, 23);
    let runtime = runtime(&unique("names"))?;
    let mut test = Test::new(&runtime)?;
    let longest = "q".repeat(longest_of_truth);
    test.spawn(&longest)?;
    let longer = "q".repeat(longest_of_truth + 1);
    let Err(Error::Name(why)) = runtime.spawn_kind(KIND, &longer, Placement::Dedicated, json!(null)) else {
        panic!("a quadcopter called {longer} was made");
    };
    // `.follower` is its longest member's: the whole name is a character more than triq's 32.
    assert!(why.contains(&format!("{longer}.follower")) && why.contains("32"), "{why}");
    // A group is made whole or not at all.
    assert_eq!(named(&runtime, &format!("{longer}.")), Vec::<String>::new());
    test.step()?;
    assert!(test.heard.listed(&format!("{longest}.body")).is_some(), "{:?}", test.heard.bodies);
    assert_eq!(test.heard.bodies.len(), 1, "{:?}", test.heard.bodies);
    Ok(())
}

#[test]
fn a_name_with_a_dot_is_a_quadcopter_of_that_name() -> triq::Result {
    let runtime = runtime(&unique("dots"))?;
    let mut test = Test::new(&runtime)?;
    test.spawn("d.e")?;
    assert_eq!(node(&runtime, "d.e.cascade").map(|info| info.group), Some("d.e".to_owned()));
    assert!(test.until(1.0, |heard| heard.state.contains_key("d.e"))?, "{:?}", test.heard.state.keys());
    assert!(test.heard.listed("d.e.body").is_some(), "{:?}", test.heard.bodies);
    Ok(())
}

#[test]
fn a_runtime_without_the_pool_the_stacks_run_in_is_refused() -> triq::Result {
    let runtime = Runtime::new(&unique("pool"))?;
    let Err(Error::Unknown(why)) = offer(&runtime, WorldSettings::default()) else {
        panic!("the quadcopters were offered on a runtime with no pool for their stacks");
    };
    assert!(why.contains(STACK), "{why}");
    Ok(())
}

#[test]
fn the_kind_quadcopter_is_offered_beside_the_other_and_one_made_is_its_ten_nodes_wired_to_fly_on_its_estimate()
-> triq::Result {
    assert_eq!(QUADCOPTER, ON_ESTIMATE);
    let runtime = runtime(&unique("estimated"))?;
    let _world = offer(&runtime, WorldSettings::default())?;
    let factories = runtime.inventory().factories;
    let kinds: Vec<&str> = factories.iter().map(|factory| factory.kind.as_str()).collect();
    // Both kinds of estimator are offered: the group's, and the other for a person to put in its place.
    for kind in [KIND, ON_ESTIMATE, IMU, GNSS, BAROMETER, MAGNETOMETER, ROSCOPTER, GPS_HEIGHT] {
        assert!(kinds.contains(&kind), "{kind} is not among {kinds:?}");
    }
    runtime.spawn_kind(ON_ESTIMATE, "alpha", Placement::Dedicated, json!(null))?;
    let nodes = named(&runtime, "alpha.");
    let members = ["baro", "body", "cascade", "estimator", "follower", "gnss", "imu", "mag", "manager", "planner"];
    assert_eq!(nodes, members.map(|member| format!("alpha.{member}")));
    // Its estimator is the one that reads the GPS's altitude too.
    assert_eq!(node(&runtime, "alpha.estimator").expect("the node is there").kind, GPS_HEIGHT);

    let mut heard: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for name in &nodes {
        let info = node(&runtime, name).expect("the node is there");
        assert_eq!(info.group, "alpha", "{name}");
        // The body is the world's; the sensors, the estimator and the stack run in the pool.
        let placement = if name == "alpha.body" { None } else { Some(Placement::pool(STACK)) };
        assert_eq!(info.placement, placement, "{name}");
        for input in info.inputs {
            let sources = input.sources.into_iter().map(|source| source.output).collect();
            heard.insert(format!("{name}/{}", input.port.name), sources);
        }
    }
    let from = |output: &str| vec![format!("{}/alpha.{output}", runtime.name())];
    let wired = BTreeMap::from([
        ("alpha.baro/mounts".to_owned(), from("body/mounts")),
        ("alpha.body/rotors".to_owned(), vec![]),
        ("alpha.body/wrench".to_owned(), from("cascade/wrench")),
        ("alpha.cascade/command".to_owned(), from("follower/command")),
        ("alpha.cascade/estimate".to_owned(), from("estimator/estimate")),
        ("alpha.estimator/barometer".to_owned(), from("baro/reading")),
        ("alpha.estimator/gnss".to_owned(), from("gnss/reading")),
        ("alpha.estimator/imu".to_owned(), from("imu/reading")),
        ("alpha.estimator/magnetometer".to_owned(), from("mag/reading")),
        ("alpha.follower/estimate".to_owned(), from("estimator/estimate")),
        ("alpha.follower/trajectory".to_owned(), from("manager/trajectory")),
        ("alpha.gnss/mounts".to_owned(), from("body/mounts")),
        ("alpha.imu/mounts".to_owned(), from("body/mounts")),
        ("alpha.mag/mounts".to_owned(), from("body/mounts")),
        ("alpha.manager/estimate".to_owned(), from("estimator/estimate")),
        ("alpha.manager/mission".to_owned(), from("planner/mission")),
    ]);
    assert_eq!(heard, wired);
    Ok(())
}

#[test]
fn each_node_of_a_quadcopter_on_its_estimate_has_the_settings_its_group_gives_it() -> triq::Result {
    let runtime = runtime(&unique("estimated_settings"))?;
    let _world = offer(&runtime, WorldSettings::default())?;
    runtime.spawn_kind(ON_ESTIMATE, "alpha", Placement::Dedicated, json!({ "ignored": true }))?;
    let shown = |member: &str| node(&runtime, &format!("alpha.{member}")).map(|info| info.params);
    let quadcopter = Quadcopter::default();
    // The manager is told that its body starts where it rests on the ground, 0.1 m up, and for
    // how long that is worth remembering, and keeps clear of the ground by the margin; the
    // estimator is told its sensors.
    let margin = quadcopter.height_margin().expect("the default sensors give a margin");
    let estimator = quadcopter.estimator().expect("the default sensors make an estimator");
    let own = RouteSettings::default();
    let manager = RouteSettings {
        min_height: own.min_height + margin,
        takeoff_height: own.takeoff_height + margin,
        landing_depth: own.landing_depth + margin,
        start_height: Some(0.1),
        start_memory: Some(estimator.height_memory().expect("the default sensors give a memory")),
        ..own
    };
    let follower = FollowerSettings { induced_drag: 0.05, ..FollowerSettings::default() };
    let expected: [(&str, Value); 10] = [
        ("body", serde_json::to_value(BodySettings { hangs: true, ..BodySettings::default() })?),
        ("planner", serde_json::to_value(PlannerSettings::default())?),
        ("manager", serde_json::to_value(manager)?),
        ("follower", serde_json::to_value(follower)?),
        ("cascade", serde_json::to_value(CascadeSettings::default())?),
        ("imu", serde_json::to_value(ImuSettings::default())?),
        ("gnss", serde_json::to_value(GnssSettings::default())?),
        ("baro", serde_json::to_value(BarometerSettings::default())?),
        ("mag", serde_json::to_value(MagnetometerSettings::default())?),
        ("estimator", serde_json::to_value(estimator)?),
    ];
    for (member, settings) in expected {
        assert_eq!(shown(member), Some(settings), "{member}");
    }
    Ok(())
}

#[test]
fn in_a_world_of_another_rate_a_quadcopters_imu_reads_at_the_worlds() -> triq::Result {
    let runtime = runtime(&unique("rate"))?;
    let _world = offer(&runtime, WorldSettings { rate_hz: 250.0, ..WorldSettings::default() })?;
    runtime.spawn_kind(ON_ESTIMATE, "alpha", Placement::Dedicated, json!(null))?;
    let imu = node(&runtime, "alpha.imu").map(|info| info.params);
    assert_eq!(imu, Some(serde_json::to_value(ImuSettings { hz: 250.0, ..ImuSettings::default() })?));
    Ok(())
}

#[test]
fn on_its_estimate_a_name_one_longer_than_the_longest_is_refused_and_says_why() -> triq::Result {
    // triq's 32 characters for a node's whole name, less `.estimator`.
    let longest_on_estimate = longest_name(&Quadcopter::default().on_estimate()?);
    assert_eq!(longest_on_estimate, 22);
    let runtime = runtime(&unique("estimated_names"))?;
    let mut test = Test::new(&runtime)?;
    let longest = "q".repeat(longest_on_estimate);
    test.spawn_on_estimate(&longest)?;
    let longer = "q".repeat(longest_on_estimate + 1);
    let Err(Error::Name(why)) = runtime.spawn_kind(ON_ESTIMATE, &longer, Placement::Dedicated, json!(null)) else {
        panic!("a quadcopter called {longer} was made");
    };
    assert!(why.contains(&format!("{longer}.estimator")) && why.contains("32"), "{why}");
    assert_eq!(named(&runtime, &format!("{longer}.")), Vec::<String>::new());
    test.step()?;
    assert!(test.heard.listed(&format!("{longest}.body")).is_some(), "{:?}", test.heard.bodies);
    assert_eq!(test.heard.bodies.len(), 1, "{:?}", test.heard.bodies);
    Ok(())
}
