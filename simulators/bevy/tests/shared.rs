//! The scene on a runtime that the program made, and that offers other kinds of node as well.
use serde_json::json;
use triq::prelude::*;
use triq::{Group, Remote};
use triq_message_types::Pose;
use triq_simulator_bevy::{CAMERA, RIG};

#[derive(Ports)]
#[allow(dead_code)]
struct Listener {
    pose: Input<Pose>,
}

/// A kind of node of some other crate, which the same program offers.
struct Other;

impl Node for Other {
    type Ports = Listener;
    type Params = ();
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self)
    }
    fn run(&mut self, _: &mut Listener) -> triq::Result {
        Ok(())
    }
}

#[test]
fn the_scene_is_offered_on_a_runtime_that_offers_other_kinds_as_well() -> triq::Result {
    let name = format!("shared{}", std::process::id());
    // The runtime is the program's. It offers what it likes on it, and then the scene has it:
    // Bevy keeps the main thread from there on, and the runtime with it.
    let runtime = Runtime::new(&name)?;
    runtime.register::<Other>("other")?;
    let _app = triq_simulator_bevy::app(runtime, true, 60.0)?;
    let offered: Vec<String> = Remote::open(&name)?.inventory()?.factories.into_iter().map(|f| f.kind).collect();
    assert_eq!(offered, [CAMERA, "other", RIG]);
    Ok(())
}

#[test]
fn a_group_of_the_scenes_kinds_is_offered_on_the_runtime_the_scene_keeps() -> triq::Result {
    let name = format!("grouped{}", std::process::id());
    let app = triq_simulator_bevy::app(Runtime::new(&name)?, true, 60.0)?;
    // A group is made of kinds its runtime offers already, and the scene offers its own as it is
    // built. So the program offers the group on the runtime the scene keeps, once it is built.
    let rig_and_camera = Group::new()
        .spawn(RIG, "rig", Placement::Dedicated, json!(null))
        .spawn(CAMERA, "camera", Placement::Dedicated, json!(null))
        .connect("rig/mounts", "camera/mounts");
    triq_simulator_bevy::runtime(&app).register_group("rig_and_camera", rig_and_camera)?;
    let offered: Vec<String> = Remote::open(&name)?.inventory()?.factories.into_iter().map(|f| f.kind).collect();
    assert_eq!(offered, [CAMERA, RIG, "rig_and_camera"]);
    Ok(())
}
