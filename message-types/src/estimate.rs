//! What an estimator can say beside its estimate.
use triq::prelude::*;

/// How an estimator is doing. Its estimate itself is a [`Motion`](crate::Motion).
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("EstimatorStatus")]
pub struct EstimatorStatus {
    /// The time of the estimate this goes with.
    pub time: f64,
    /// What it takes the gyroscope to read when nothing turns, in radians per second.
    pub gyro_bias: [f64; 3],
    /// Where on the earth its north, east and down are measured from: latitude and longitude
    /// in degrees, and metres above mean sea level. Means nothing until `located`.
    pub origin: [f64; 3],
    /// How unsure it is of each thing it estimates, as a variance: position (3), velocity (3),
    /// roll, pitch and yaw (3), and gyro bias (3).
    pub variance: [f64; 12],
    /// How many readings it has refused.
    pub rejected: u64,
    /// Whether it has an origin yet.
    pub located: bool,
}
