//! Estimators of how a vehicle moves, as triq nodes.
//!
//! An estimator hears a vehicle's sensors and sends its estimate as a `Motion`: what a body
//! sends as the truth about itself, so that whatever hears one can hear the other.
//!
//! The arithmetic is in plain modules an estimator is built of: [`model`] is the state and how
//! it moves with an IMU reading, [`measurements`] what each other sensor should read, and
//! [`filter`] the prediction and the correction. [`Roscopter`] is ROScopter's estimator made of
//! them, as a plain struct.
pub mod filter;
pub mod measurements;
pub mod model;
mod roscopter;

pub use roscopter::{Estimate, Roscopter, RoscopterSettings};
