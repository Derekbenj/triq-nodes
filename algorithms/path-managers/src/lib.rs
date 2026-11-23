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
//! | `error.rs` | [`Error`] | what can be wrong with a leg |
//! | `limits.rs` | [`Limits`] | how fast every leg may go and turn, and how hard it may accelerate |
//! | `pose.rs` | [`Pose`], [`nearest_heading`] | where a leg starts and ends, the short way to a heading, and the way between |
//! | `quintic.rs` | [`QuinticLeg`] | rest to rest by ROScopter's smoothstep, along a line and round a turn |
//! | `trapezoidal.rs` | [`TrapezoidalLeg`] | rest to rest at its limits: speed up, cruise, slow down |
//! | `bernstein.rs` | [`bernstein::Bernstein`] | polynomials in Bernstein form, and bounds that hold over their whole time |
//! | `spline.rs` | [`SplineLeg`], [`SplineLimits`], [`MotionBounds`] | rest to rest through snap, admitted only when its whole curve keeps its limits |
//! | `brake.rs` | [`Brake`] | a moving start brought to rest where it naturally stops |
//! | `profile.rs` | [`Profile`], [`Leg`] | which kind of leg a mission flies, as a setting, and one type that is any kind of leg |
pub mod bernstein;
mod brake;
mod error;
mod limits;
mod pose;
mod profile;
mod quintic;
mod spline;
mod trapezoidal;

pub use brake::Brake;
pub use error::Error;
pub use limits::Limits;
pub use pose::{Pose, nearest_heading};
pub use profile::{Leg, Profile};
pub use quintic::QuinticLeg;
pub use spline::{MotionBounds, SplineLeg, SplineLimits};
pub use trapezoidal::TrapezoidalLeg;
