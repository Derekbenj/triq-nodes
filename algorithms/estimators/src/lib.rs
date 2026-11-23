//! Estimators of how a vehicle moves, as triq nodes.
//!
//! An estimator hears a vehicle's sensors and sends its estimate as a `Motion`: what a body
//! sends as the truth about itself, so that whatever hears one can hear the other.
pub mod filter;
pub mod measurements;
pub mod model;
