//! From a moving start, through snap, to rest at a place: a degree-9 polynomial in Bernstein form.
use crate::bernstein::{Bernstein, Value};
use crate::error::{check, check_time};
use crate::transition::search;
use crate::{Error, Pose, nearest_heading, quintic};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use triq_message_types::Trajectory;

/// What a spline keeps within, beside a speed and an acceleration.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SplineLimits {
    /// Metres per second cubed: the length of the jerk.
    pub max_jerk: f64,
    /// Metres per second to the fourth: the length of the snap.
    pub max_snap: f64,
    /// Radians per second, either way.
    pub max_yaw_rate: f64,
    /// Radians per second squared, either way.
    pub max_yaw_acceleration: f64,
}

impl Default for SplineLimits {
    fn default() -> Self {
        // What flightstack flew its spline with, in `config/noisy-rectangle-spline.toml`.
        Self { max_jerk: 20.0, max_snap: 100.0, max_yaw_rate: 0.3, max_yaw_acceleration: 0.5 }
    }
}

impl SplineLimits {
    /// Why these limits cannot be used, if they cannot.
    pub fn check(&self) -> Result<(), String> {
        let named = [
            ("max_jerk", self.max_jerk),
            ("max_snap", self.max_snap),
            ("max_yaw_rate", self.max_yaw_rate),
            ("max_yaw_acceleration", self.max_yaw_acceleration),
        ];
        match named.into_iter().find(|(_, value)| !(value.is_finite() && *value > 0.0)) {
            Some((name, value)) => Err(format!("{name} is {value}: it must be more than zero")),
            None => Ok(()),
        }
    }
}

/// The most a leg moves, over the whole of it: proven from its curve, never less than it
/// reaches. Speed, acceleration, jerk and snap are lengths, in metres and seconds; the yaw rate
/// and acceleration are radians and seconds, either way.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MotionBounds {
    pub speed: f64,
    pub acceleration: f64,
    pub jerk: f64,
    pub snap: f64,
    pub yaw_rate: f64,
    pub yaw_acceleration: f64,
}

/// From a moving start, where it is and its velocity, acceleration, jerk and snap and its yaw
/// rate and acceleration, to rest at a place through snap: one degree-9 polynomial in time along
/// each axis and one for yaw. It is smooth enough to have a jerk and a snap, and to be followed
/// by another from any moment of it without a jump in either.
///
/// Its duration begins at an estimate and grows by a quarter at a time until the whole curve,
/// not only where it is sampled, keeps all six of its limits, and then until a caller's own test
/// of its [`MotionBounds`] admits it.
#[derive(Debug, Clone, PartialEq)]
pub struct SplineLeg {
    start: Pose,
    /// Where it ends, with its yaw the short way round from the start's.
    finish: Pose,
    /// How it moves; none if it stays where it starts.
    motion: Option<Motion>,
    bounds: MotionBounds,
}

/// The curves of a spline: its position from the start's, its yaw from the start's, and their rates.
#[derive(Debug, Clone, PartialEq)]
struct Motion {
    position: Bernstein<DVec3>,
    velocity: Bernstein<DVec3>,
    acceleration: Bernstein<DVec3>,
    jerk: Bernstein<DVec3>,
    snap: Bernstein<DVec3>,
    yaw: Bernstein<f64>,
    yaw_rate: Bernstein<f64>,
    yaw_acceleration: Bernstein<f64>,
}

impl SplineLeg {
    /// From `start` to rest at `finish`, within `max_speed`, `max_acceleration` and `limits`.
    pub fn new(
        start: Trajectory,
        finish: Pose,
        max_speed: f64,
        max_acceleration: f64,
        limits: SplineLimits,
    ) -> Result<Self, Error> {
        Self::with_admission(start, finish, max_speed, max_acceleration, limits, |_| true)
    }

    /// As [`SplineLeg::new`], and also only when `admits` passes the leg's bounds, which it is
    /// asked for each duration that keeps the limits: a vehicle's own test of what it can fly.
    /// A leg that stands still must be admitted too.
    pub fn with_admission(
        start: Trajectory,
        finish: Pose,
        max_speed: f64,
        max_acceleration: f64,
        limits: SplineLimits,
        mut admits: impl FnMut(MotionBounds) -> bool,
    ) -> Result<Self, Error> {
        let from = Pose { position: start.position, yaw: start.yaw };
        let SplineLimits { max_jerk, max_snap, max_yaw_rate, max_yaw_acceleration } = limits;
        check(&from, &finish, &[max_speed, max_acceleration, max_jerk, max_snap, max_yaw_rate, max_yaw_acceleration])?;
        let most = [max_speed, max_acceleration, max_jerk, max_snap];
        // Its velocity, acceleration, jerk and snap.
        let leaving = [start.velocity, start.acceleration, start.jerk, start.snap].map(DVec3::from);
        let turning = [start.yaw_rate, start.yaw_acceleration];
        if !leaving.iter().all(|value| value.is_finite()) || !turning.iter().all(|value| value.is_finite()) {
            return Err(Error::NotFinite);
        }
        if leaving.iter().zip(most).any(|(value, most)| value.length() > most)
            || start.yaw_rate.abs() > max_yaw_rate
            || start.yaw_acceleration.abs() > max_yaw_acceleration
        {
            return Err(Error::StartBeyondLimits);
        }
        let finish = Pose { yaw: nearest_heading(start.yaw, finish.yaw)?, ..finish };
        let line = DVec3::from(finish.position) - DVec3::from(start.position);
        let turn = finish.yaw - start.yaw;
        let still = leaving.iter().all(|value| *value == DVec3::ZERO) && turning == [0.0; 2];
        if still && line == DVec3::ZERO && turn == 0.0 {
            let bounds = MotionBounds::default();
            if !admits(bounds) {
                return Err(Error::NoDuration);
            }
            return Ok(Self { start: from, finish, motion: None, bounds });
        }
        // The longest of a quintic leg's time over the distance, the shortest times the turn
        // allows at its yaw rate and its yaw acceleration, and the times to stop the start's
        // speed and yaw rate.
        let estimate = quintic::duration(line.length(), max_speed, max_acceleration)
            .max(turn.abs() / max_yaw_rate)
            .max((turn.abs() / max_yaw_acceleration).sqrt())
            .max(leaving[0].length() / max_acceleration)
            .max(start.yaw_rate.abs() / max_yaw_acceleration);
        if !estimate.is_finite() {
            return Err(Error::NotFinite);
        }
        // With nothing to time it by but a start that accelerates, its limits' own time.
        let estimate = if estimate > 0.0 { estimate } else { max_speed / max_acceleration };
        search(estimate, |duration| {
            let position = Bernstein::new(points(line, leaving, duration), duration);
            let velocity = position.derivative();
            let acceleration = velocity.derivative();
            let jerk = acceleration.derivative();
            let snap = jerk.derivative();
            // A trajectory carries no yaw jerk or snap, so its yaw starts with neither.
            let yaw =
                Bernstein::new(points(turn, [start.yaw_rate, start.yaw_acceleration, 0.0, 0.0], duration), duration);
            let yaw_rate = yaw.derivative();
            let yaw_acceleration = yaw_rate.derivative();
            let kept = velocity.within(max_speed)
                && acceleration.within(max_acceleration)
                && jerk.within(max_jerk)
                && snap.within(max_snap)
                && yaw_rate.within(max_yaw_rate)
                && yaw_acceleration.within(max_yaw_acceleration);
            if !kept {
                return None;
            }
            // Each limit is proven too, and so the smaller of the two is a bound as well.
            let bounds = MotionBounds {
                speed: velocity.bound().min(max_speed),
                acceleration: acceleration.bound().min(max_acceleration),
                jerk: jerk.bound().min(max_jerk),
                snap: snap.bound().min(max_snap),
                yaw_rate: yaw_rate.bound().min(max_yaw_rate),
                yaw_acceleration: yaw_acceleration.bound().min(max_yaw_acceleration),
            };
            let motion = Motion { position, velocity, acceleration, jerk, snap, yaw, yaw_rate, yaw_acceleration };
            admits(bounds).then_some(Self { start: from, finish, motion: Some(motion), bounds })
        })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        self.motion.as_ref().map_or(0.0, |motion| motion.position.duration())
    }

    /// The most it moves, over the whole leg.
    pub fn bounds(&self) -> MotionBounds {
        self.bounds
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        let Some(motion) = self.motion.as_ref().filter(|motion| elapsed < motion.position.duration()) else {
            return Ok(self.finish.at_rest());
        };
        Ok(Trajectory {
            time: 0.0,
            position: (DVec3::from(self.start.position) + motion.position.at(elapsed)).to_array(),
            velocity: motion.velocity.at(elapsed).to_array(),
            acceleration: motion.acceleration.at(elapsed).to_array(),
            jerk: motion.jerk.at(elapsed).to_array(),
            snap: motion.snap.at(elapsed).to_array(),
            yaw: self.start.yaw + motion.yaw.at(elapsed),
            yaw_rate: motion.yaw_rate.at(elapsed),
            yaw_acceleration: motion.yaw_acceleration.at(elapsed),
        })
    }
}

/// The control points of a degree-9 polynomial from zero that leaves with `leaving`, its
/// velocity, acceleration, jerk and snap, and comes to rest at `end` after `duration`.
///
/// Its k-th derivative at its start is 9!/(9 - k)! times the k-th forward difference of b₀ to
/// bₖ, over Tᵏ: 9, 72, 504 and 3024 times. With b₀ = 0 and v, a, j, s the four rates times
/// Tᵏ over those, b₁ = v, b₂ - 2b₁ = a, b₃ - 3b₂ + 3b₁ = j and b₄ - 4b₃ + 6b₂ - 4b₁ = s, which
/// give the points below in turn. Its last five are all `end`, so that the first four of its
/// derivatives there are zero.
fn points<V: Value>(end: V, leaving: [V; 4], duration: f64) -> Vec<V> {
    let [velocity, acceleration, jerk, snap] = leaving;
    let v = velocity * (duration / 9.0);
    let a = acceleration * (duration.powi(2) / 72.0);
    let j = jerk * (duration.powi(3) / 504.0);
    let s = snap * (duration.powi(4) / 3024.0);
    let fourth = v * 4.0 + a * 6.0 + j * 4.0 + s;
    vec![V::default(), v, v * 2.0 + a, v * 3.0 + a * 3.0 + j, fourth, end, end, end, end, end]
}
