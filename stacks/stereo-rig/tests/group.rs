//! The stereo rig as one kind: what the program offers, and the nodes and wires one is made of.
//!
//! The program is built here by the same call its `main` makes, without a window, and is not
//! run: a group is made and wired by the runtime alone. (Its cameras draw nothing until it runs.)
use serde_json::{Value, json};
use triq::NodeInfo;
use triq::prelude::*;
use triq_algorithm_stereo_depth::{KIND, StereoParams};
use triq_simulator_bevy::{BODIES, CAMERA, CameraParams, RIG, RigParams};
use triq_stack_stereo_rig::{FIRST, STEREO_RIG};

/// The program, on a runtime called after `name`, and `check` of that runtime.
fn on_the_program(name: &str, check: impl FnOnce(&Runtime) -> triq::Result) -> triq::Result {
    let app = triq_stack_stereo_rig::program(Runtime::new(&format!("{name}{}", std::process::id()))?, true, 60.0)?;
    check(triq_simulator_bevy::runtime(&app))
}

/// The nodes in `group`, by name.
fn in_group(runtime: &Runtime, group: &str) -> Vec<NodeInfo> {
    runtime.inventory().nodes.into_iter().filter(|node| node.group == group).collect()
}

/// The outputs that input `port` of `node` hears.
fn heard(nodes: &[NodeInfo], node: &str, port: &str) -> Vec<String> {
    let node = nodes.iter().find(|info| info.name == node).unwrap_or_else(|| panic!("no node {node}"));
    let input = node.inputs.iter().find(|input| input.port.name == port).unwrap_or_else(|| panic!("no input {port}"));
    input.sources.iter().map(|source| source.output.clone()).collect()
}

/// The settings `node` has, as its runtime shows them.
fn settings(nodes: &[NodeInfo], node: &str) -> Value {
    let node = nodes.iter().find(|info| info.name == node).unwrap_or_else(|| panic!("no node {node}"));
    node.params.clone()
}

#[test]
fn the_program_offers_the_scenes_kinds_the_depth_node_and_the_stereo_rig() -> triq::Result {
    on_the_program("offered", |runtime| {
        let kinds: Vec<String> = runtime.inventory().factories.into_iter().map(|factory| factory.kind).collect();
        assert_eq!(kinds, [CAMERA, RIG, KIND, STEREO_RIG]);
        Ok(())
    })
}

#[test]
fn the_program_makes_a_stereo_rig_rig1_a_rig_two_cameras_on_it_and_their_depth_wired_in_its_group() -> triq::Result {
    on_the_program("made", |runtime| {
        // Beside the scene's own node, the program has made one stereo rig, and nothing else.
        let all: Vec<String> = runtime.inventory().nodes.into_iter().map(|node| node.name).collect();
        assert_eq!(all, [BODIES, "rig1.depth", "rig1.left", "rig1.rig", "rig1.right"]);
        assert_eq!(FIRST, "rig1");
        let nodes = in_group(runtime, FIRST);
        let made: Vec<(&str, &str)> = nodes.iter().map(|node| (node.name.as_str(), node.kind.as_str())).collect();
        // In the order of their names, as a runtime lists its nodes.
        assert_eq!(made, [("rig1.depth", KIND), ("rig1.left", CAMERA), ("rig1.rig", RIG), ("rig1.right", CAMERA)]);

        // The cameras ride the rig's mounts, and the depth node hears the same mounts and both
        // cameras' pictures. The rig's controller is the one wire left for a person to make.
        let from = |node: &str, port: &str| vec![format!("{}/rig1.{node}/{port}", runtime.name())];
        assert_eq!(heard(&nodes, "rig1.left", "mounts"), from("rig", "mounts"));
        assert_eq!(heard(&nodes, "rig1.right", "mounts"), from("rig", "mounts"));
        assert_eq!(heard(&nodes, "rig1.depth", "mounts"), from("rig", "mounts"));
        assert_eq!(heard(&nodes, "rig1.depth", "left"), from("left", "image"));
        assert_eq!(heard(&nodes, "rig1.depth", "right"), from("right", "image"));
        assert_eq!(heard(&nodes, "rig1.rig", "controller"), Vec::<String>::new());

        // Each has its crate's own settings, which agree with each other: two mounts 0.24 m apart,
        // the cameras' sixty degrees the depth node's. The left camera rides mount 0 and the right
        // one mount 1, which the depth node takes them to; and both ask for every frame the program
        // draws, 1000 a second being the most a camera's pacing takes.
        let rig: RigParams = serde_json::from_value(settings(&nodes, "rig1.rig"))?;
        assert_eq!(rig, RigParams::default());
        let camera = |mount| CameraParams { mount, hz: 1000.0, ..Default::default() };
        let (left, right): (CameraParams, CameraParams) = (
            serde_json::from_value(settings(&nodes, "rig1.left"))?,
            serde_json::from_value(settings(&nodes, "rig1.right"))?,
        );
        assert_eq!((left, right), (camera(0), camera(1)));
        let depth: StereoParams = serde_json::from_value(settings(&nodes, "rig1.depth"))?;
        assert_eq!(depth, StereoParams::default());
        assert_eq!((depth.left_mount, depth.right_mount, depth.fov_degrees), (0, 1, camera(0).fov_degrees));
        Ok(())
    })
}

#[test]
fn two_stereo_rigs_in_one_program_are_two_groups_wired_each_within_itself() -> triq::Result {
    on_the_program("pair", |runtime| {
        // The one the program made, and another made by its kind.
        runtime.spawn_kind(STEREO_RIG, "rig2", Placement::Dedicated, json!(null))?;
        for group in [FIRST, "rig2"] {
            let nodes = in_group(runtime, group);
            assert_eq!(nodes.len(), 4, "{group}: {nodes:?}");
            let heard_from: Vec<String> = nodes
                .iter()
                .flat_map(|node| node.inputs.iter().flat_map(|input| &input.sources))
                .map(|source| source.output.clone())
                .collect();
            // Five wires, every one of them from a node of its own group.
            assert_eq!(heard_from.len(), 5, "{group}: {heard_from:?}");
            let own = format!("{}/{group}.", runtime.name());
            assert!(heard_from.iter().all(|output| output.starts_with(&own)), "{group} hears {heard_from:?}");
        }
        Ok(())
    })
}

#[test]
fn on_a_runtime_without_the_scene_and_the_depth_node_the_stereo_rig_is_refused() -> triq::Result {
    // A group is made of kinds its runtime offers already: offered first, it is refused, and says why.
    let runtime = Runtime::new(&format!("bare{}", std::process::id()))?;
    let refused = triq_stack_stereo_rig::offer(&runtime).expect_err("a group of kinds that are not there");
    assert!(refused.to_string().contains(&format!("{RIG:?}")), "{refused}");
    Ok(())
}
