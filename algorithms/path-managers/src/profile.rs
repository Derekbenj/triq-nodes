//! Which kind of leg a mission flies, and one type that is any kind of leg.
use crate::{Brake, Error, Limits, Pose, QuinticLeg, SplineLeg, SplineLimits, TrapezoidalLeg};
use serde::de::{self, Deserializer, MapAccess, Visitor};
use serde::{Deserialize, Serialize};
use triq_message_types::Trajectory;

/// Which kind of leg a path manager flies each leg of a mission with: a setting. As JSON it is
/// `"quintic"`, `"trapezoidal"`, `"spline"` with the spline's default limits, or
/// `{"spline": {...}}` with either of them, the other taking its default. A name or a field it
/// does not know is an error.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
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
    pub fn check(&self) -> Result<(), Error> {
        match self {
            Profile::Spline(limits) => limits.check(),
            Profile::Quintic | Profile::Trapezoidal => Ok(()),
        }
    }
}

/// The names a profile may be written as.
const NAMES: &[&str] = &["quintic", "trapezoidal", "spline"];

impl<'de> Deserialize<'de> for Profile {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_any(Written)
    }
}

/// A profile as it is written: a name, or a spline with its limits.
struct Written;

impl<'de> Visitor<'de> for Written {
    type Value = Profile;

    fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(r#""quintic", "trapezoidal", "spline", or {"spline": {...}}"#)
    }

    fn visit_str<E: de::Error>(self, name: &str) -> Result<Profile, E> {
        match name {
            "quintic" => Ok(Profile::Quintic),
            "trapezoidal" => Ok(Profile::Trapezoidal),
            "spline" => Ok(Profile::Spline(SplineLimits::default())),
            other => Err(E::unknown_variant(other, NAMES)),
        }
    }

    fn visit_map<M: MapAccess<'de>>(self, mut map: M) -> Result<Profile, M::Error> {
        let profile = match map.next_key::<String>()?.as_deref() {
            Some("spline") => Profile::Spline(map.next_value()?),
            Some(other) => return Err(de::Error::unknown_variant(other, &["spline"])),
            None => return Err(de::Error::invalid_length(0, &self)),
        };
        if map.next_key::<String>()?.is_some() {
            return Err(de::Error::custom("a profile is one name, or a spline with its limits"));
        }
        Ok(profile)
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

    /// `start`, moving, brought to rest where it naturally stops, as `profile` brakes: from its
    /// velocity for a quintic or trapezoidal profile, and from its velocity and acceleration for a
    /// spline. From any finite start there is one; see [`Brake`] for which limits it keeps.
    pub fn brake(profile: Profile, start: &Trajectory, limits: Limits) -> Result<Self, Error> {
        Ok(Leg::Brake(match profile {
            Profile::Quintic | Profile::Trapezoidal => Brake::cubic(start, limits)?,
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
