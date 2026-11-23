//! Rest to rest along a straight line, as ROScopter's path manager flies a leg.
use crate::error::{check, check_time};
use crate::{Error, Pose, nearest_heading};
use glam::DVec3;
use triq_message_types::Trajectory;

/// From rest at one pose to rest at another, along the straight line between them. A fraction
/// `t` of the way through its time, it is a fraction `s = t³(10 - 15t + 6t²)` of the way along,
/// ROScopter's quintic smoothstep, whose rate and acceleration are zero at both ends. Its yaw
/// turns the same fraction of the short way round.
///
/// Its jerk jumps at both ends, so it is not smooth enough to have one: it leaves jerk and snap
/// zero.
#[derive(Debug, Clone, PartialEq)]
pub struct QuinticLeg {
    start: Pose,
    /// Where it ends, with its yaw the short way round from the start's.
    finish: Pose,
    duration: f64,
}

impl QuinticLeg {
    /// The quickest such leg from `start` to `finish` that goes no faster than `max_speed` and
    /// accelerates no harder than `max_acceleration`.
    pub fn new(start: Pose, finish: Pose, max_speed: f64, max_acceleration: f64) -> Result<Self, Error> {
        check(&start, &finish, &[max_speed, max_acceleration])?;
        let finish = Pose { yaw: nearest_heading(start.yaw, finish.yaw)?, ..finish };
        let length = DVec3::from(start.position).distance(DVec3::from(finish.position));
        if length == 0.0 && finish.yaw != start.yaw {
            return Err(Error::NoLength);
        }
        let duration = duration(length, max_speed, max_acceleration);
        if !duration.is_finite() {
            return Err(Error::NotFinite);
        }
        Ok(Self { start, finish, duration })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        self.duration
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        if elapsed >= self.duration {
            return Ok(self.finish.at_rest());
        }
        let (t, duration) = (elapsed / self.duration, self.duration);
        let along = t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
        let rate = 30.0 * (t * (1.0 - t)).powi(2) / duration;
        let acceleration = 60.0 * t * (1.0 - t) * (1.0 - 2.0 * t) / duration.powi(2);
        let start = DVec3::from(self.start.position);
        let line = DVec3::from(self.finish.position) - start;
        let turn = self.finish.yaw - self.start.yaw;
        Ok(Trajectory {
            position: (start + line * along).to_array(),
            velocity: (line * rate).to_array(),
            acceleration: (line * acceleration).to_array(),
            yaw: self.start.yaw + turn * along,
            yaw_rate: turn * rate,
            yaw_acceleration: turn * acceleration,
            ..Trajectory::default()
        })
    }
}

/// How long a quintic leg `length` metres long takes, at most `max_speed` and `max_acceleration`.
///
/// The smoothstep's rate `s' = 30t²(1 - t)²` peaks halfway, at 30/16 = 1.875, so the speed
/// `length s' / T` keeps its limit when `T ≥ 1.875 length / max_speed`. Its acceleration
/// `s'' = 60t(1 - t)(1 - 2t)` peaks where `s''' = 60(1 - 6t + 6t²)` is zero, at `t = (3 ∓ √3)/6`,
/// where `t(1 - t) = 1/6` and `1 - 2t = ±1/√3`: there it is `±10/√3`, and the acceleration
/// `length s'' / T²` keeps its limit when `T² ≥ 10/√3 length / max_acceleration`.
pub(crate) fn duration(length: f64, max_speed: f64, max_acceleration: f64) -> f64 {
    (1.875 * length / max_speed).max((10.0 / 3f64.sqrt() * length / max_acceleration).sqrt())
}
