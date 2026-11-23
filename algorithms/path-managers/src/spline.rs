//! Rest to rest through snap: a degree-9 smoothstep in Bernstein form, along a line and round a turn.
use crate::bernstein::Bernstein;
use crate::error::{check_limits, check_time};
use crate::pose::Way;
use crate::{Error, Limits, Pose};
use serde::{Deserialize, Serialize};
use triq_message_types::Trajectory;

/// What a spline keeps within, beside its [`Limits`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SplineLimits {
    /// Metres per second cubed: the length of the jerk.
    pub max_jerk: f64,
    /// Metres per second to the fourth: the length of the snap.
    pub max_snap: f64,
}

impl Default for SplineLimits {
    fn default() -> Self {
        // What flightstack flew its spline with, in `config/noisy-rectangle-spline.toml`.
        Self { max_jerk: 20.0, max_snap: 100.0 }
    }
}

impl SplineLimits {
    /// Why these limits cannot be used, if they cannot.
    pub fn check(&self) -> Result<(), String> {
        let named = [("max_jerk", self.max_jerk), ("max_snap", self.max_snap)];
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

/// The degree-9 smoothstep S = 126u⁵ - 420u⁶ + 540u⁷ - 315u⁸ + 70u⁹ in Bernstein form: five
/// control points at 0 and five at 1, so that its first four derivatives are zero at both ends.
const SMOOTHSTEP: [f64; 10] = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0];

/// From rest at one pose to rest at another through snap, smooth enough to have a jerk and a snap.
/// A fraction u of the way through its time it is a fraction S(u) of the way along the line between
/// them and round the short way from one heading to the other, as its way allows (see
/// [`QuinticLeg`](crate::QuinticLeg)): its line keeps speed, acceleration, jerk and snap within
/// their limits, and its turn the yaw rate and acceleration.
///
/// Its duration begins at the time its tightest limit needs at the smoothstep's peak rates, and
/// grows by a quarter at a time until the whole curve, not only where it is sampled, keeps every
/// limit, and then until a caller's own test of its [`MotionBounds`] admits it. Each rate falls as
/// the duration grows, so that without an admission test one is always found. Its yaw never turns
/// back.
#[derive(Debug, Clone, PartialEq)]
pub struct SplineLeg {
    way: Way,
    /// S over the leg's time, and its rates through the fourth; none if it stays where it starts.
    motion: Option<[Bernstein<f64>; 5]>,
    bounds: MotionBounds,
}

impl SplineLeg {
    /// From `start` to rest at `finish`, within `limits` and `spline`.
    pub fn new(start: Pose, finish: Pose, limits: Limits, spline: SplineLimits) -> Result<Self, Error> {
        Self::with_admission(start, finish, limits, spline, |_| true)
    }

    /// As [`SplineLeg::new`], and also only when `admits` passes the leg's bounds, which it is
    /// asked for each duration that keeps the limits: a vehicle's own test of what it can fly.
    /// A leg that stands still must be admitted too.
    pub fn with_admission(
        start: Pose,
        finish: Pose,
        limits: Limits,
        spline: SplineLimits,
        mut admits: impl FnMut(MotionBounds) -> bool,
    ) -> Result<Self, Error> {
        limits.check()?;
        check_limits(&[spline.max_jerk, spline.max_snap])?;
        let way = Way::new(start, finish)?;
        if way.is_nowhere() {
            let bounds = MotionBounds::default();
            if !admits(bounds) {
                return Err(Error::NoDuration);
            }
            return Ok(Self { way, motion: None, bounds });
        }
        // The most each rate of S may be, from the first to the fourth. A turn has no jerk or snap limit.
        let most = [
            way.most(limits.max_speed, limits.max_yaw_rate),
            way.most(limits.max_acceleration, limits.max_yaw_acceleration),
            way.most(spline.max_jerk, f64::INFINITY),
            way.most(spline.max_snap, f64::INFINITY),
        ];
        // The k-th rate of S is its peak over Tᵏ: no more than its most when T ≥ (peak / most)^(1/k).
        let estimate = (1..=4)
            .zip(peaks())
            .zip(most)
            .fold(0.0, |longest: f64, ((order, peak), most)| longest.max((peak / most).powf(1.0 / f64::from(order))));
        if !estimate.is_finite() {
            return Err(Error::NotFinite);
        }
        lengthen_until(estimate, |duration| {
            let s = Bernstein::new(SMOOTHSTEP.to_vec(), duration);
            let rate = s.derivative();
            let change = rate.derivative();
            let jerk = change.derivative();
            let snap = jerk.derivative();
            let rates = [&rate, &change, &jerk, &snap];
            if !rates.iter().zip(most).all(|(rate, most)| rate.within(most)) {
                return None;
            }
            let (along, round) = (way.length, way.turn.abs());
            let bounds = MotionBounds {
                speed: rate.bound() * along,
                acceleration: change.bound() * along,
                jerk: jerk.bound() * along,
                snap: snap.bound() * along,
                yaw_rate: rate.bound() * round,
                yaw_acceleration: change.bound() * round,
            };
            let motion = Some([s, rate, change, jerk, snap]);
            admits(bounds).then(|| Self { way: way.clone(), motion, bounds })
        })
    }

    /// Seconds from start to finish.
    pub fn duration(&self) -> f64 {
        self.motion.as_ref().map_or(0.0, |motion| motion[0].duration())
    }

    /// Where it ends, its yaw the short way round from the start's.
    pub fn finish(&self) -> Pose {
        self.way.finish
    }

    /// The most it moves, over the whole leg.
    pub fn bounds(&self) -> MotionBounds {
        self.bounds
    }

    /// Where to be `elapsed` seconds after the leg began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        let Some(motion) = self.motion.as_ref().filter(|motion| elapsed < motion[0].duration()) else {
            return Ok(self.way.finish.at_rest());
        };
        Ok(self.way.at(motion.each_ref().map(|rate| rate.at(elapsed))))
    }
}

/// The smoothstep's largest rate of each order from the first to the fourth, with u = t/T.
/// S' = 630u⁴(1 - u)⁴ peaks halfway at 315/128. With x = 1 - 2u: S'' = (315/8) x(1 - x²)³ peaks
/// at x² = 1/7; S''' = -(315/4)(1 - x²)²(1 - 7x²) peaks halfway at 315/4; and
/// S'''' = (315/2) x(1 - x²)(42x² - 18) peaks where 35x⁴ - 30x² + 3 = 0.
fn peaks() -> [f64; 4] {
    let x2 = (30.0 - 480f64.sqrt()) / 70.0;
    [
        315.0 / 128.0,
        315.0 / 8.0 * 216.0 / 343.0 / 7f64.sqrt(),
        315.0 / 4.0,
        315.0 / 2.0 * x2.sqrt() * (1.0 - x2) * (18.0 - 42.0 * x2),
    ]
}

/// How many durations [`lengthen_until`] tries: the last is 1.25⁶³, about a million, times the first.
const TRIES: usize = 64;

/// What `leg` gives for the first of the durations from `estimate`, each a quarter longer than
/// the last, for which it gives something; `NoDuration` if it gives nothing for any.
fn lengthen_until<T>(estimate: f64, mut leg: impl FnMut(f64) -> Option<T>) -> Result<T, Error> {
    let mut duration = estimate;
    for _ in 0..TRIES {
        if let Some(leg) = leg(duration) {
            return Ok(leg);
        }
        duration *= 1.25;
    }
    Err(Error::NoDuration)
}
