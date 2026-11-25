//! Estimators of how a vehicle moves, as triq nodes.
//!
//! An estimator hears a vehicle's sensors and sends its estimate as a `Motion`: what a body
//! sends as the truth about itself, so that whatever hears one can hear the other.
//!
//! [`offer`] puts this crate's kinds of node on a program's runtime:
//!
//! - `estimator_roscopter`, [`RoscopterNode`]: hears `imu`, `gnss`, `barometer` and
//!   `magnetometer`, sends `estimate` and `status`.
//!
//! The arithmetic is in plain modules an estimator is built of: [`model`] is the state and how
//! it moves with an IMU reading, [`measurements`] what each other sensor should read, and
//! [`filter`] the prediction and the correction; [`report`] is what an estimator sends, and how
//! sure it is against the truth. [`Roscopter`] is ROScopter's estimator made of them, as a plain
//! struct.
pub mod corrections;
pub mod filter;
pub mod gap;
pub mod lockout;
pub mod measurements;
pub mod model;
pub mod readings;
pub mod report;
mod roscopter;
pub mod starting;

pub use roscopter::{Answer, Roscopter, RoscopterNode, RoscopterPorts, RoscopterSettings};

/// The kind of node a [`Roscopter`] is.
pub const ROSCOPTER: &str = "estimator_roscopter";

/// Offer this crate's kinds of node on `runtime`. The runtime runs each on the thread it is
/// placed on: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<RoscopterNode>(ROSCOPTER)
}
