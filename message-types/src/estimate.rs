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
    /// Where on the earth its position is measured from: latitude and longitude in degrees,
    /// and metres above mean sea level. An estimator that is told where the world's origin
    /// is measures from there, as the world does. One that is not takes its first fix.
    /// Means nothing until `located`.
    pub origin: [f64; 3],
    /// How unsure it is of each thing it estimates, as the filter holds them: the variance of
    /// its north, east and down, of its velocity along the body's own front, right and down,
    /// of its roll, pitch and yaw, and of its gyro bias.
    pub variance: [f64; 12],
    /// How many readings of each sensor it has refused.
    pub rejected_gnss: u64,
    pub rejected_barometer: u64,
    pub rejected_magnetometer: u64,
    /// Whether it has an origin yet.
    pub located: bool,
}
