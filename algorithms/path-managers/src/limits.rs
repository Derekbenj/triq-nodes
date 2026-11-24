//! What every leg keeps within.
use crate::Error;
use crate::error::check_limits;
use serde::{Deserialize, Serialize};

/// How fast a leg may go and turn, and how hard it may speed up or slow down either: a setting.
/// Every leg from rest to rest keeps all four over its whole time; a brake says which it keeps.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Limits {
    /// Metres per second: the length of the velocity.
    pub max_speed: f64,
    /// Metres per second squared: the length of the acceleration.
    pub max_acceleration: f64,
    /// Radians per second, either way.
    pub max_yaw_rate: f64,
    /// Radians per second squared, either way.
    pub max_yaw_acceleration: f64,
}

impl Default for Limits {
    fn default() -> Self {
        // flightstack's RouteConfig flies at 3 m/s, and its spline was flown at 0.3 rad/s and
        // 0.5 rad/s² (`config/noisy-rectangle-spline.toml`). Its 5 m/s² is more than the cascade's
        // quadcopter has: (0.85 / 0.65 - 1) g = 3.0 m/s² up at its most throttle, 3.8 down at its
        // least, and 4.6 across at its 25° of tilt (`CascadeSettings::default`).
        Self { max_speed: 3.0, max_acceleration: 2.5, max_yaw_rate: 0.3, max_yaw_acceleration: 0.5 }
    }
}

impl Limits {
    /// Why these limits cannot be kept, if they cannot: the first that is not a finite number
    /// more than zero.
    pub fn check(&self) -> Result<(), Error> {
        check_limits(&[
            ("max_speed", self.max_speed),
            ("max_acceleration", self.max_acceleration),
            ("max_yaw_rate", self.max_yaw_rate),
            ("max_yaw_acceleration", self.max_yaw_acceleration),
        ])
    }
}
