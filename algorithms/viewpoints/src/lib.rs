//! Where to look from, as triq nodes.
//!
//! Neither kind draws anything, or needs whatever does: each hears how something moves, a body's
//! own `state` or an estimator's `estimate`, and sends what a renderer already takes.
//!
//! [`offer`] puts this crate's kinds of node on a program's runtime:
//!
//! - `chase`, [`ChaseNode`]: hears `motion`, and a `controller` if one is wired; sends `mounts`,
//!   one place for a camera that follows the body, as a body sends its own mounts. A camera
//!   that rides a body's mount rides this one the same way. [`Chase`] is its arithmetic.
//! - `shown`, [`ShownNode`]: hears `motion`; sends `bodies`, a list of one body where the motion
//!   is, as a physics world sends its bodies. Whatever draws a world's bodies draws this one:
//!   a vehicle from its estimate, where there is no world. [`Shown`] is its arithmetic.
//!
//! | File | What it is |
//! | --- | --- |
//! | `chase.rs` | [`Chase`], [`ChaseSettings`]: where the camera is, and which way it looks |
//! | `chase/node.rs` | [`ChaseNode`], [`ChasePorts`]: the chase as a node |
//! | `shown.rs` | [`Shown`], [`ShownSettings`]: a motion as a body to draw |
//! | `shown/node.rs` | [`ShownNode`], [`ShownPorts`]: that as a node |
mod chase;
mod shown;

pub use chase::{Chase, ChaseNode, ChasePorts, ChaseSettings};
pub use shown::{Shown, ShownNode, ShownPorts, ShownSettings};

/// The kind of node a [`Chase`] is.
pub const CHASE: &str = "chase";

/// The kind of node a [`Shown`] is.
pub const SHOWN: &str = "shown";

/// Offer this crate's kinds of node on `runtime`. The runtime runs each on the thread it is
/// placed on: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<ChaseNode>(CHASE)?;
    runtime.register::<ShownNode>(SHOWN)
}
