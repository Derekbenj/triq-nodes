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
//! | `pose.rs` | [`Pose`], [`nearest_heading`] | where a leg starts and ends, and the short way to a heading |
//! | `quintic.rs` | [`QuinticLeg`] | rest to rest along a straight line, by ROScopter's smoothstep |
//! | `linear.rs` | [`LinearLeg`] | a straight line at constant acceleration between two speeds |
//! | `trapezoidal.rs` | [`TrapezoidalLeg`] | rest to rest at a speed and an acceleration limit: speed up, cruise, slow down |
//! | `bernstein.rs` | [`bernstein::Bernstein`] | polynomials in Bernstein form, and bounds that hold over their whole time |
//! | `transition.rs` | [`QuinticTransition`] | from a moving start to rest at a place, timed so that its whole curve keeps its limits |
//! | `spline.rs` | [`SplineLeg`], [`SplineLimits`], [`MotionBounds`] | from a moving start to rest through snap, admitted only when its whole curve keeps its limits |
//! | `profile.rs` | [`Profile`], [`Leg`] | which kind of leg a mission flies, as a setting, and one type that is any kind of leg |
pub mod bernstein;
mod error;
mod linear;
mod pose;
mod profile;
mod quintic;
mod spline;
mod transition;
mod trapezoidal;

pub use error::Error;
pub use linear::LinearLeg;
pub use pose::{Pose, nearest_heading};
pub use profile::{Leg, Profile};
pub use quintic::QuinticLeg;
pub use spline::{MotionBounds, SplineLeg, SplineLimits};
pub use transition::QuinticTransition;
pub use trapezoidal::TrapezoidalLeg;
