//! Rest to rest at its limits: speed up, cruise, slow down, along a line and round a turn.
use crate::error::check_time;
use crate::pose::Way;
use crate::{Error, Limits, Pose};
use triq_message_types::Trajectory;

/// From rest at one pose to rest at another, as quickly as its limits allow, a fraction s of the
/// way along the line between them and round the short way from one heading to the other. As
/// its way requires (see [`QuinticLeg`](crate::QuinticLeg)), s' is at most min(v/L, ω/|turn|) and
/// s'' at most min(a/L, α/|turn|): it speeds up at the most s'' to the most s', goes at that, and
/// slows down at the most s'' to rest. A way too short to reach the most s' peaks halfway, where
/// s'² = s'' × 1, and does not cruise.
///
/// Its position and velocity are continuous. Its acceleration jumps where it starts and stops
/// cruising, so it has no jerk or snap.
#[derive(Debug, Clone, PartialEq)]
pub struct TrapezoidalLeg {
    way: Way,
    /// The rate of s it cruises at, or peaks at on a short way.
    peak: f64,
    /// The acceleration of s while it speeds up and slows down.
    change: f64,
    /// How long it takes to speed up, and to slow down.
    ramp: f64,
    duration: f64,
}

impl TrapezoidalLeg {
    /// The quickest such leg from `start` to `finish` within `limits`.
    pub fn new(start: Pose, finish: Pose, limits: Limits) -> Result<Self, Error> {
        limits.check()?;
        let way = Way::new(start, finish)?;
        if way.is_nowhere() {
            return Ok(Self { way, peak: 0.0, change: 0.0, ramp: 0.0, duration: 0.0 });
        }
        let rate = way.rate_limit(limits.max_speed, limits.max_yaw_rate);
        let change = way.rate_limit(limits.max_acceleration, limits.max_yaw_acceleration);
        let peak = rate.min(change.sqrt());
        let ramp = peak / change;
        // Speeding up and slowing down cover peak × ramp of the way between them, in 2 × ramp; it
        // cruises the rest at the peak.
        let duration = 2.0 * ramp + (1.0 - peak * ramp) / peak;
        if !duration.is_finite() {
            return Err(Error::NotFinite);
        }
        Ok(Self { way, peak, change, ramp, duration })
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
        let (peak, change, ramp) = (self.peak, self.change, self.ramp);
        let [s, rate, change] = if elapsed < ramp {
            [0.5 * change * elapsed * elapsed, change * elapsed, change]
        } else if elapsed < self.duration - ramp {
            [0.5 * change * ramp * ramp + peak * (elapsed - ramp), peak, 0.0]
        } else {
            let left = self.duration - elapsed;
            [1.0 - 0.5 * change * left * left, change * left, -change]
        };
        Ok(self.way.at([s, rate, change, 0.0, 0.0]))
    }
}
