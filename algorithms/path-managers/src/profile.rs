//! Which kind of leg a mission flies, and one type that is any kind of leg.
use crate::{Brake, Error, Limits, Pose, QuinticLeg, SplineLeg, SplineLimits, TrapezoidalLeg};
use serde::{Deserialize, Serialize};
use triq_message_types::Trajectory;

/// Which kind of leg a path manager flies each leg of a mission with: a setting. As JSON it is
/// `"quintic"`, `"trapezoidal"`, or `{"spline": {...}}` with either of the spline's limits, the
/// other taking its default. A name it does not know is an error, and so is a field the spline's
/// limits do not know: they refuse it themselves.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Profile {
    /// ROScopter's smoothstep: a [`QuinticLeg`].
    #[default]
    Quintic,
    /// Speed up, cruise, slow down: a [`TrapezoidalLeg`], quicker, with jumps in acceleration.
    Trapezoidal,
    /// A [`SplineLeg`], smooth through snap, within these limits as well.
    Spline(SplineLimits),
}

impl Profile {
    /// Why this profile cannot be flown, if it cannot.
    pub fn check(&self) -> Result<(), String> {
        match self {
            Profile::Spline(limits) => limits.check(),
            Profile::Quintic | Profile::Trapezoidal => Ok(()),
        }
    }
}

/// Any kind of leg.
#[derive(Debug, Clone, PartialEq)]
pub enum Leg {
    Quintic(QuinticLeg),
    Trapezoidal(TrapezoidalLeg),
    Spline(SplineLeg),
    Brake(Brake),
}

impl Leg {
    /// The leg `profile` flies from rest at `start` to rest at `finish`, within `limits`.
    pub fn new(profile: Profile, start: Pose, finish: Pose, limits: Limits) -> Result<Self, Error> {
        Ok(match profile {
            Profile::Quintic => Leg::Quintic(QuinticLeg::new(start, finish, limits)?),
            Profile::Trapezoidal => Leg::Trapezoidal(TrapezoidalLeg::new(start, finish, limits)?),
            Profile::Spline(spline) => Leg::Spline(SplineLeg::new(start, finish, limits, spline)?),
        })
    }

    /// `start`, moving, brought to rest where it naturally stops, as `profile` brakes: through
    /// acceleration for a quintic or trapezoidal profile, through snap for a spline. From a start
    /// within `limits` there is always one; see [`Brake`] for which limits it keeps.
    pub fn brake(profile: Profile, start: &Trajectory, limits: Limits) -> Result<Self, Error> {
        Ok(Leg::Brake(match profile {
            Profile::Quintic | Profile::Trapezoidal => Brake::quintic(start, limits)?,
            Profile::Spline(spline) => Brake::spline(start, limits, spline)?,
        }))
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        match self {
            Leg::Quintic(leg) => leg.duration(),
            Leg::Trapezoidal(leg) => leg.duration(),
            Leg::Spline(leg) => leg.duration(),
            Leg::Brake(leg) => leg.duration(),
        }
    }

    /// Where it ends, at rest: where the next leg starts from.
    pub fn finish(&self) -> Pose {
        match self {
            Leg::Quintic(leg) => leg.finish(),
            Leg::Trapezoidal(leg) => leg.finish(),
            Leg::Spline(leg) => leg.finish(),
            Leg::Brake(leg) => leg.finish(),
        }
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        match self {
            Leg::Quintic(leg) => leg.sample(elapsed),
            Leg::Trapezoidal(leg) => leg.sample(elapsed),
            Leg::Spline(leg) => leg.sample(elapsed),
            Leg::Brake(leg) => leg.sample(elapsed),
        }
    }
}
