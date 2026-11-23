//! Controllers of a multirotor, and the followers that tell them where to fly, as triq nodes.
//!
//! A controller hears how the vehicle moves, as a `Motion`, and what it is to hold, and sends
//! the force and torque to hold it with. It takes the truth from a body or an estimate from
//! an estimator alike.
//!
//! [`offer`] puts this crate's kinds of node on a program's runtime:
//!
//! - `controller_cascade`, [`CascadeNode`]: hears `estimate` and `command`, sends `wrench`.
//!
//! The arithmetic is in plain structs: [`Pid`] is one loop, and [`Cascade`] ROScopter's chain
//! of them.
mod cascade;
mod flatness;
mod follower;
mod following;
mod pid;
mod quaternion;

pub use cascade::{Cascade, CascadeNode, CascadePorts, CascadeSettings};
pub use flatness::{FlatnessFollower, FlatnessSettings, attitude_reference};
pub use follower::{Follower, FollowerSettings};
pub use pid::{Pid, PidGains};
pub use quaternion::{QuaternionController, QuaternionSettings};

/// The kind of node a [`Cascade`] is.
pub const CASCADE: &str = "controller_cascade";

/// Offer this crate's kinds of node on `runtime`. The runtime runs each on the thread it is
/// placed on: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<CascadeNode>(CASCADE)
}
