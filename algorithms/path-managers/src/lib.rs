//! Path managers, as triq nodes.
//!
//! A path manager hears a mission and how the vehicle moves, and sends where the vehicle
//! should be at each moment on its way from one waypoint to the next.
//!
//! A leg is the way from one place to the next, as a function of the time since it began. It
//! knows how long it takes, and is sampled as a [`triq_message_types::Trajectory`] whose `time`
//! it leaves zero, for whoever sends it to fill in.
//!
//! | File | Leg | What it is |
//! | --- | --- | --- |
//! | `pose.rs` | [`Pose`], [`nearest_heading`], [`Error`] | where a leg starts and ends, and the short way to a heading |
//! | `quintic.rs` | [`QuinticLeg`] | rest to rest along a straight line, by ROScopter's smoothstep |
mod pose;
mod quintic;

pub use pose::{Error, Pose, nearest_heading};
pub use quintic::QuinticLeg;
