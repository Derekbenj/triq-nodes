//! What every leg keeps within.
use crate::Error;
use crate::error::check_limits;

/// How fast a leg may go and turn, and how hard it may speed up or slow down either. Every leg
/// from rest to rest keeps all four over its whole time; a brake says which it keeps.
#[derive(Debug, Clone, Copy, PartialEq)]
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

impl Limits {
    /// Whether each is a finite number more than zero.
    pub(crate) fn check(&self) -> Result<(), Error> {
        check_limits(&[self.max_speed, self.max_acceleration, self.max_yaw_rate, self.max_yaw_acceleration])
    }
}
