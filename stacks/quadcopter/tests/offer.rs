//! The kind `quadcopter_truth` on a runtime of the test's, offered by the library's own `offer`:
//! what it is made of, how it is wired, where its nodes run, and the names it takes.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use triq::prelude::*;
use triq_algorithm_controllers::{CASCADE, TRAJECTORY_FOLLOWER};
use triq_algorithm_path_managers::MANAGER;
use triq_algorithm_path_planners::PLANNER;
use triq_physics_rapier::{MULTIROTOR, WorldSettings};
use triq_stack_quadcopter::{LONGEST_NAME, MEMBERS, POOL, QUADCOPTER_TRUTH, Quadcopter, offer, runtime};

#[test]
fn the_kind_is_offered_and_one_made_is_its_five_nodes_in_its_group_wired_as_the_stack_and_run_in_the_pool()
-> triq::Result {
    let runtime = runtime(&unique("made"))?;
    let _world = offer(&runtime, WorldSettings::default())?;
    let factories = runtime.inventory().factories;
    let kinds: Vec<&str> = factories.iter().map(|factory| factory.kind.as_str()).collect();
    for kind in [QUADCOPTER_TRUTH, MULTIROTOR, PLANNER, MANAGER, TRAJECTORY_FOLLOWER, CASCADE] {
        assert!(kinds.contains(&kind), "{kind} is not among {kinds:?}");
    }
    runtime.spawn_kind(QUADCOPTER_TRUTH, "alpha", Placement::Dedicated, json!(null))?;
    let nodes = named(&runtime, "alpha.");
    assert_eq!(nodes, ["alpha.body", "alpha.cascade", "alpha.follower", "alpha.manager", "alpha.planner"]);
    let mut members = MEMBERS.map(|member| format!("alpha.{member}"));
    members.sort();
    assert_eq!(nodes, members);

    // Each input of each of its nodes, and the outputs it hears.
    let mut heard: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for name in &nodes {
        let info = node(&runtime, name).expect("the node is there");
        assert_eq!(info.group, "alpha", "{name}");
        // The body is the world's to run, on the program's own thread; the rest run in the pool.
        let placement = if name == "alpha.body" { None } else { Some(Placement::pool(POOL)) };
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
    runtime.spawn_kind(QUADCOPTER_TRUTH, "alpha", Placement::Dedicated, json!({ "ignored": true }))?;
    let given = Quadcopter::default();
    let shown = |member: &str| node(&runtime, &format!("alpha.{member}")).map(|info| info.params);
    let expected: [(&str, Value); 5] = [
        ("body", serde_json::to_value(&given.body)?),
        ("planner", serde_json::to_value(&given.planner)?),
        ("manager", serde_json::to_value(given.manager)?),
        ("follower", serde_json::to_value(&given.follower)?),
        ("cascade", serde_json::to_value(&given.cascade)?),
    ];
    for (member, settings) in expected {
        assert_eq!(shown(member), Some(settings), "{member}");
    }
    Ok(())
}

#[test]
fn a_name_one_longer_than_the_longest_is_refused_and_says_why() -> triq::Result {
    let runtime = runtime(&unique("names"))?;
    let mut test = Test::new(&runtime)?;
    let longest = "q".repeat(LONGEST_NAME);
    test.spawn(&longest)?;
    let longer = "q".repeat(LONGEST_NAME + 1);
    let Err(Error::Name(why)) = runtime.spawn_kind(QUADCOPTER_TRUTH, &longer, Placement::Dedicated, json!(null)) else {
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
fn a_runtime_without_the_pool_the_stacks_run_in_is_refused() -> triq::Result {
    let runtime = Runtime::new(&unique("pool"))?;
    let Err(Error::Unknown(why)) = offer(&runtime, WorldSettings::default()) else {
        panic!("the quadcopters were offered on a runtime with no pool for their stacks");
    };
    assert!(why.contains(POOL), "{why}");
    Ok(())
}
