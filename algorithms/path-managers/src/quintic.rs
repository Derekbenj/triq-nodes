//! Rest to rest by ROScopter's quintic smoothstep, along a line and round a turn.
use crate::error::check_time;
use crate::pose::Way;
use crate::{Error, Limits, Pose};
use triq_message_types::Trajectory;

/// From rest at one pose to rest at another. A fraction u of the way through its time, it is a
/// fraction s = u³(10 - 15u + 6u²) of the way along the straight line between them and round the
/// short way from one heading to the other: ROScopter's quintic smoothstep, whose rate and
/// acceleration are zero at both ends.
///
/// It takes the shortest time that keeps its limits. With s' at most min(v/L, ω/|turn|) and s''
/// at most min(a/L, α/|turn|), as [`Limits`] and its way require: s' = 30u²(1 - u)²/T peaks
/// halfway at 1.875/T, so T ≥ 1.875 / s'max; s'' = 60u(1 - u)(1 - 2u)/T² peaks where
/// s''' = 60(1 - 6u + 6u²)/T³ is zero, at u = (3 ∓ √3)/6, where u(1 - u) = 1/6 and 1 - 2u = ±1/√3,
/// at 10/√3/T², so T² ≥ 10/√3 / s''max.
///
/// Its jerk jumps at both ends, so it is not smooth enough to have one: it leaves jerk and snap
/// zero.
#[derive(Debug, Clone, PartialEq)]
pub struct QuinticLeg {
    way: Way,
    duration: f64,
}

impl QuinticLeg {
    /// The quickest such leg from `start` to `finish` within `limits`.
    pub fn new(start: Pose, finish: Pose, limits: Limits) -> Result<Self, Error> {
        limits.check()?;
        let way = Way::new(start, finish)?;
        let rate = way.rate_limit(limits.max_speed, limits.max_yaw_rate);
        let change = way.rate_limit(limits.max_acceleration, limits.max_yaw_acceleration);
        // With nowhere to go both are infinite, and it takes no time.
        let duration = (1.875 / rate).max((10.0 / 3f64.sqrt() / change).sqrt());
        if !duration.is_finite() {
            return Err(Error::NotFinite);
        }
        Ok(Self { way, duration })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        self.duration
    }

    /// Where it ends, its yaw the short way round from the start's.
    pub fn finish(&self) -> Pose {
        self.way.finish
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        if elapsed >= self.duration {
            return Ok(self.way.finish.at_rest());
        }
        let (u, duration) = (elapsed / self.duration, self.duration);
        let s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        let rate = 30.0 * (u * (1.0 - u)).powi(2) / duration;
        let change = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / duration.powi(2);
        Ok(self.way.at([s, rate, change, 0.0, 0.0]))
    }
}
