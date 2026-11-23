//! Which kind of leg a mission flies, and one type that is any kind of leg.
use crate::{Error, Pose, QuinticLeg, QuinticTransition, SplineLeg, SplineLimits, TrapezoidalLeg};
use serde::{Deserialize, Serialize};
use triq_message_types::Trajectory;

/// Which kind of leg a path manager flies each leg of a mission with: a setting. As JSON it is
/// `"quintic"`, `"trapezoidal"`, or `{"spline": {...}}` with any of the spline's limits, the
/// others taking their defaults.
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
    Transition(QuinticTransition),
    Spline(SplineLeg),
}

impl Leg {
    /// The leg `profile` flies from `start` to rest at `finish`, going no faster than
    /// `max_speed` and accelerating no harder than `max_acceleration`.
    ///
    /// From a start at rest, a quintic or trapezoidal profile flies its own leg. Neither can
    /// leave a moving start without a jump, so from one, moving or turning or accelerating
    /// either, they fly a [`QuinticTransition`]; the start's jerk and snap they do not match.
    /// A spline profile flies a [`SplineLeg`] from either.
    pub fn new(
        profile: Profile,
        start: Trajectory,
        finish: Pose,
        max_speed: f64,
        max_acceleration: f64,
    ) -> Result<Self, Error> {
        let at_rest = start.velocity == [0.0; 3]
            && start.acceleration == [0.0; 3]
            && start.yaw_rate == 0.0
            && start.yaw_acceleration == 0.0;
        let from = Pose { position: start.position, yaw: start.yaw };
        Ok(match profile {
            Profile::Spline(limits) => Leg::Spline(SplineLeg::new(start, finish, max_speed, max_acceleration, limits)?),
            _ if !at_rest => Leg::Transition(QuinticTransition::new(start, finish, max_speed, max_acceleration)?),
            Profile::Quintic => Leg::Quintic(QuinticLeg::new(from, finish, max_speed, max_acceleration)?),
            Profile::Trapezoidal => Leg::Trapezoidal(TrapezoidalLeg::new(from, finish, max_speed, max_acceleration)?),
        })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        match self {
            Leg::Quintic(leg) => leg.duration(),
            Leg::Trapezoidal(leg) => leg.duration(),
            Leg::Transition(leg) => leg.duration(),
            Leg::Spline(leg) => leg.duration(),
        }
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        match self {
            Leg::Quintic(leg) => leg.sample(elapsed),
            Leg::Trapezoidal(leg) => leg.sample(elapsed),
            Leg::Transition(leg) => leg.sample(elapsed),
            Leg::Spline(leg) => leg.sample(elapsed),
        }
    }
}
