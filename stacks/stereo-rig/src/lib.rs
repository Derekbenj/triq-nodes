//! A rig flown with a game controller, two cameras on it, and the depth they see, in one program.
//!
//! The program offers a stereo rig as one kind: the rig, its two cameras side by side and the
//! depth node that hears them, wired together. Nothing of a physics world is in it: the rig goes
//! where the controller sends it.
//!
//! ```text
//! controller ─▶ rig ─▶ mounts ─▶ left camera, on mount 0 ─▶ image ─▶ depth ─▶ depth
//!                         ├────▶ right camera, on mount 1 ─▶ image ─▶
//!                         └──────────────────────────────────────────▶
//! ```
//!
//! The depth node hears the mounts the cameras ride, and so the rig's `spacing` is the one
//! number that says how far apart the cameras are.
//!
//! [`program`] builds the whole program, as its `main` does; [`offer`] offers the kind alone, on a
//! runtime that offers the kinds it is made of.
use bevy::app::App;
use serde_json::json;
use triq::{Group, Placement, Runtime};
use triq_algorithm_stereo_depth::KIND as DEPTH;
use triq_simulator_bevy::{CAMERA, RIG};

/// The kind of node this crate offers: a whole stereo rig, as a group of nodes.
pub const STEREO_RIG: &str = "stereo_rig";

/// The stereo rig the program makes as it starts.
pub const FIRST: &str = "rig1";

/// The program: on `runtime`, what the depth crate offers, the scene with what it offers, and
/// `stereo_rig`, and the stereo rig `rig1` made of them. Bevy keeps the main thread, and the
/// runtime with it: run what this returns there. `headless` and `fps` are the scene's, as
/// `triq_simulator_bevy::app` has them.
pub fn program(runtime: Runtime, headless: bool, fps: f64) -> triq::Result<App> {
    triq_algorithm_stereo_depth::offer(&runtime)?;
    let app = triq_simulator_bevy::app(runtime, headless, fps)?;
    // The scene's kinds are offered as it is built, and a stereo rig is made of them.
    let runtime = triq_simulator_bevy::runtime(&app);
    offer(runtime)?;
    runtime.spawn_kind(STEREO_RIG, FIRST, Placement::Dedicated, json!(null))?;
    Ok(app)
}

/// Offer stereo rigs on `runtime`, as the kind `stereo_rig`. The runtime offers the scene's
/// `rig` and `camera` and the depth crate's `stereo_depth_cpu` already: a group is made of kinds
/// that are there. A stereo rig asked for as `rig1` is the nodes `rig1.rig`, `rig1.left`,
/// `rig1.right` and `rig1.depth`, in the group `rig1`.
pub fn offer(runtime: &Runtime) -> triq::Result {
    runtime.register_group(STEREO_RIG, stereo_rig())
}

/// A rig, a camera on each of its two mounts, and the depth node that hears them, wired. Each
/// has its crate's own settings, which agree with each other: two mounts 0.24 m apart, and the
/// cameras' field of view the depth node's. The left camera rides mount 0 and the right one
/// mount 1, where the depth node takes them to be.
///
/// Both cameras send every frame the program draws, so that the two pictures of a frame always
/// pair. Asked for fewer pictures than there are frames, each camera picks its frames by its own
/// clock: two made together start in step and pair, but two that fall out of step, on a frame
/// one is late for, can settle on alternate frames and never pair again. 1000 a second, the most
/// a camera's pacing takes, is every frame however fast the program draws.
fn stereo_rig() -> Group {
    let camera = |mount: u32| json!({ "mount": mount, "hz": 1000.0 });
    Group::new()
        .spawn(RIG, "rig", Placement::Dedicated, json!(null))
        .spawn(CAMERA, "left", Placement::Dedicated, camera(0))
        .spawn(CAMERA, "right", Placement::Dedicated, camera(1))
        .spawn(DEPTH, "depth", Placement::Dedicated, json!(null))
        .connect("rig/mounts", "left/mounts")
        .connect("rig/mounts", "right/mounts")
        .connect("rig/mounts", "depth/mounts")
        .connect("left/image", "depth/left")
        .connect("right/image", "depth/right")
}
