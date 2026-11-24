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
use serde_json::json;
use triq::{Group, Placement, Runtime};
use triq_algorithm_stereo_depth::KIND as DEPTH;
use triq_simulator_bevy::{CAMERA, RIG};

/// The kind of node this crate offers: a whole stereo rig, as a group of nodes.
pub const STEREO_RIG: &str = "stereo_rig";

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
/// mount 1, where the depth node takes them to be. Both are asked for 120 pictures a second, and
/// so send every frame of a program that draws as many or fewer, as this one does without a
/// window or on a display of up to 120 Hz. Asked for fewer than it draws, two cameras can
/// settle on alternate frames, and their pictures never pair.
fn stereo_rig() -> Group {
    let camera = |mount: u32| json!({ "mount": mount, "hz": 120.0 });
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
