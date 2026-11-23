//! Rest to rest at a speed and an acceleration limit: speed up, cruise, slow down.
use crate::error::{check, check_time};
use crate::{Error, LinearLeg, Pose, nearest_heading};
use glam::DVec3;
use triq_message_types::Trajectory;

/// From rest at one pose to rest at another, along the straight line between them, as quickly
/// as a speed and an acceleration limit allow: at full acceleration up to the speed limit, at
/// that speed, and at full acceleration down to rest. A leg too short to reach its speed limit
/// peaks halfway, at the speed where `v² = aL`, and does not cruise.
///
/// Each piece is a [`LinearLeg`], so its yaw turns the short way, by as much for each metre
/// along. Its position and velocity are continuous. Its acceleration jumps where its pieces
/// join, so it has no jerk or snap.
#[derive(Debug, Clone, PartialEq)]
pub struct TrapezoidalLeg {
    /// Speeding up, cruising if it reaches its speed limit, and slowing down; none if it stays
    /// where it starts.
    pieces: Vec<LinearLeg>,
    /// Where it ends, with its yaw the short way round from the start's.
    finish: Pose,
    duration: f64,
}

impl TrapezoidalLeg {
    /// The quickest such leg from `start` to `finish` that goes no faster than `max_speed` and
    /// accelerates no harder than `max_acceleration`.
    pub fn new(start: Pose, finish: Pose, max_speed: f64, max_acceleration: f64) -> Result<Self, Error> {
        check(&start, &finish, &[max_speed, max_acceleration])?;
        let finish = Pose { yaw: nearest_heading(start.yaw, finish.yaw)?, ..finish };
        let line = DVec3::from(finish.position) - DVec3::from(start.position);
        let length = line.length();
        if !length.is_finite() {
            return Err(Error::NotFinite);
        }
        if length == 0.0 {
            if finish.yaw != start.yaw {
                return Err(Error::NoLength);
            }
            return Ok(Self { pieces: Vec::new(), finish, duration: 0.0 });
        }
        let peak = max_speed.min((max_acceleration * length).sqrt());
        // Speeding up to its peak takes as far as slowing down from it, v²/2a: at most half the way.
        let ramp = (peak * peak / (2.0 * max_acceleration) / length).min(0.5);
        if ramp == 0.0 {
            // So slow for its length that speeding up covers no distance a number can hold.
            return Err(Error::NotFinite);
        }
        let turn = finish.yaw - start.yaw;
        let at = |fraction: f64| Pose {
            position: (DVec3::from(start.position) + line * fraction).to_array(),
            yaw: start.yaw + turn * fraction,
        };
        let (reached, slowing) = (at(ramp), at(1.0 - ramp));
        let mut pieces = vec![LinearLeg::new(start, reached, 0.0, peak)?];
        // A short leg turns round halfway. Rounding can leave its ramp a hair short of half the
        // way, with no distance between the two halves to cruise over.
        let braking = if slowing.position == reached.position {
            reached
        } else {
            pieces.push(LinearLeg::new(reached, slowing, peak, peak)?);
            slowing
        };
        pieces.push(LinearLeg::new(braking, finish, peak, 0.0)?);
        let duration = pieces.iter().map(LinearLeg::duration).sum();
        Ok(Self { pieces, finish, duration })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        self.duration
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        let mut began = 0.0;
        for piece in &self.pieces {
            if elapsed < began + piece.duration() {
                // Less than the rounded sum is less than the exact sum, so the rounded
                // difference is never past the piece's end.
                return piece.sample(elapsed - began);
            }
            began += piece.duration();
        }
        Ok(self.finish.at_rest())
    }
}
