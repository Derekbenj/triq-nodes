//! From a moving start to rest at a place, as a quintic in Bernstein form.
use crate::bernstein::{Bernstein, Value};
use crate::error::{check, check_time};
use crate::{Error, Pose, nearest_heading, quintic};
use glam::DVec3;
use triq_message_types::Trajectory;

/// From a moving start, where it is, how fast it goes and accelerates, and its yaw and their
/// rates, to rest at a place: one quintic in time along each axis and one for yaw. It may bend to
/// leave the way the start was going.
///
/// Its duration begins at an estimate, the longer of a quintic leg's over the distance and the
/// time to stop at full braking, and grows by a quarter at a time until the whole curve, not only
/// where it is sampled, keeps the speed and acceleration limits. Its yaw is not limited. Its jerk
/// jumps at its end, so it leaves jerk and snap zero.
#[derive(Debug, Clone, PartialEq)]
pub struct QuinticTransition {
    start: Pose,
    /// Where it ends, with its yaw the short way round from the start's.
    finish: Pose,
    /// From the start's position.
    position: Bernstein<DVec3>,
    velocity: Bernstein<DVec3>,
    acceleration: Bernstein<DVec3>,
    /// From the start's yaw.
    yaw: Bernstein<f64>,
    yaw_rate: Bernstein<f64>,
    yaw_acceleration: Bernstein<f64>,
}

impl QuinticTransition {
    /// From `start`, moving, to rest at `finish`, going no faster than `max_speed` and
    /// accelerating no harder than `max_acceleration`. The start's jerk and snap are not matched.
    pub fn new(start: Trajectory, finish: Pose, max_speed: f64, max_acceleration: f64) -> Result<Self, Error> {
        let from = Pose { position: start.position, yaw: start.yaw };
        check(&from, &finish, &[max_speed, max_acceleration])?;
        let (start_velocity, start_acceleration) = (DVec3::from(start.velocity), DVec3::from(start.acceleration));
        let rates = [start.yaw_rate, start.yaw_acceleration];
        if !start_velocity.is_finite() || !start_acceleration.is_finite() || !rates.iter().all(|rate| rate.is_finite())
        {
            return Err(Error::NotFinite);
        }
        if start_velocity.length() > max_speed || start_acceleration.length() > max_acceleration {
            return Err(Error::StartBeyondLimits);
        }
        let finish = Pose { yaw: nearest_heading(start.yaw, finish.yaw)?, ..finish };
        let line = DVec3::from(finish.position) - DVec3::from(start.position);
        let estimate = quintic::duration(line.length(), max_speed, max_acceleration)
            .max(start_velocity.length() / max_acceleration);
        if !estimate.is_finite() {
            return Err(Error::NotFinite);
        }
        // With no distance and no speed to time it by, its limits' own time.
        let estimate = if estimate > 0.0 { estimate } else { max_speed / max_acceleration };
        search(estimate, |duration| {
            let position = Bernstein::new(points(line, start_velocity, start_acceleration, duration), duration);
            let velocity = position.derivative();
            let acceleration = velocity.derivative();
            if !(velocity.within(max_speed) && acceleration.within(max_acceleration)) {
                return None;
            }
            let turn = points(finish.yaw - start.yaw, start.yaw_rate, start.yaw_acceleration, duration);
            let yaw = Bernstein::new(turn, duration);
            let yaw_rate = yaw.derivative();
            let yaw_acceleration = yaw_rate.derivative();
            Some(Self { start: from, finish, position, velocity, acceleration, yaw, yaw_rate, yaw_acceleration })
        })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        self.position.duration()
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        if elapsed >= self.duration() {
            return Ok(self.finish.at_rest());
        }
        Ok(Trajectory {
            position: (DVec3::from(self.start.position) + self.position.at(elapsed)).to_array(),
            velocity: self.velocity.at(elapsed).to_array(),
            acceleration: self.acceleration.at(elapsed).to_array(),
            yaw: self.start.yaw + self.yaw.at(elapsed),
            yaw_rate: self.yaw_rate.at(elapsed),
            yaw_acceleration: self.yaw_acceleration.at(elapsed),
            ..Trajectory::default()
        })
    }
}

/// The control points of a quintic from zero that leaves at `velocity` and `acceleration` and
/// comes to rest at `end` after `duration`.
///
/// A quintic's rate at its start is 5(b₁ - b₀)/T, and its acceleration 20(b₂ - 2b₁ + b₀)/T². At
/// its end they are the same of b₅, b₄ and b₃, which are all `end`, so that it ends at rest.
fn points<V: Value>(end: V, velocity: V, acceleration: V, duration: f64) -> Vec<V> {
    let second = velocity * (duration / 5.0);
    let third = second * 2.0 + acceleration * (duration * duration / 20.0);
    vec![V::default(), second, third, end, end, end]
}

/// How many durations a search tries: the last is 1.25⁶³, about a million, times the first.
const TRIES: usize = 64;

/// The first of the durations from `estimate`, each a quarter longer than the last, for which
/// `leg` gives a leg.
pub(crate) fn search<T>(estimate: f64, mut leg: impl FnMut(f64) -> Option<T>) -> Result<T, Error> {
    let mut duration = estimate;
    for _ in 0..TRIES {
        if let Some(leg) = leg(duration) {
            return Ok(leg);
        }
        duration *= 1.25;
    }
    Err(Error::NoDuration)
}
