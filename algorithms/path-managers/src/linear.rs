//! A straight line at constant acceleration between two speeds.
use crate::error::{check, check_time};
use crate::{Error, Pose, nearest_heading};
use glam::DVec3;
use triq_message_types::Trajectory;

/// From one pose to another along the straight line between them, at a constant acceleration
/// from one speed to another: ROScopter's linear interpolation, in closed form rather than
/// integrated step by step. Its yaw turns the short way, by as much for each metre along.
///
/// Unless its finish speed is zero it is still moving when it ends, so what comes after is for
/// whoever made it to say: it cannot be sampled after its end. It has no jerk or snap.
#[derive(Debug, Clone, PartialEq)]
pub struct LinearLeg {
    start: Pose,
    /// Where it ends, with its yaw the short way round from the start's.
    finish: Pose,
    /// Which way along the line it goes, of length one.
    direction: DVec3,
    start_speed: f64,
    finish_speed: f64,
    acceleration: f64,
    /// Radians turned for each metre along.
    yaw_per_metre: f64,
    duration: f64,
}

impl LinearLeg {
    /// From `start` at `start_speed` to `finish` at `finish_speed`, in metres per second. Either
    /// may be zero, but not both.
    pub fn new(start: Pose, finish: Pose, start_speed: f64, finish_speed: f64) -> Result<Self, Error> {
        check(&start, &finish, &[])?;
        if !start_speed.is_finite() || !finish_speed.is_finite() {
            return Err(Error::NotFinite);
        }
        if start_speed < 0.0 || finish_speed < 0.0 {
            return Err(Error::NotPositive);
        }
        let finish = Pose { yaw: nearest_heading(start.yaw, finish.yaw)?, ..finish };
        let line = DVec3::from(finish.position) - DVec3::from(start.position);
        let length = line.length();
        if !length.is_finite() {
            return Err(Error::NotFinite);
        }
        if length == 0.0 {
            return Err(Error::NoLength);
        }
        if start_speed + finish_speed == 0.0 {
            return Err(Error::RestToRest);
        }
        // At a constant acceleration its mean speed is halfway between the two.
        let duration = 2.0 * length / (start_speed + finish_speed);
        let acceleration = (finish_speed - start_speed) / duration;
        if !(duration.is_finite() && duration > 0.0 && acceleration.is_finite()) {
            return Err(Error::NotFinite);
        }
        Ok(Self {
            start,
            finish,
            direction: line / length,
            start_speed,
            finish_speed,
            acceleration,
            yaw_per_metre: (finish.yaw - start.yaw) / length,
            duration,
        })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        self.duration
    }

    /// Where to be `elapsed` seconds after the leg began, up to its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        if elapsed > self.duration {
            return Err(Error::OutsideLeg);
        }
        let (position, yaw, speed) = if elapsed == self.duration {
            (self.finish.position, self.finish.yaw, self.finish_speed)
        } else {
            let along = self.start_speed * elapsed + 0.5 * self.acceleration * elapsed * elapsed;
            let position = DVec3::from(self.start.position) + self.direction * along;
            (
                position.to_array(),
                self.start.yaw + self.yaw_per_metre * along,
                self.start_speed + self.acceleration * elapsed,
            )
        };
        // Yaw is yaw_per_metre times the distance along, and so its rates are yaw_per_metre
        // times the speed and the acceleration.
        Ok(Trajectory {
            position,
            velocity: (self.direction * speed).to_array(),
            acceleration: (self.direction * self.acceleration).to_array(),
            yaw,
            yaw_rate: self.yaw_per_metre * speed,
            yaw_acceleration: self.yaw_per_metre * self.acceleration,
            ..Trajectory::default()
        })
    }
}
