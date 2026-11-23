//! A moving start brought to rest where it naturally stops.
use crate::bernstein::{Bernstein, Value};
use crate::error::{check_limits, check_time};
use crate::{Error, Limits, Pose, SplineLimits};
use glam::DVec3;
use triq_message_types::Trajectory;

/// A moving start brought to rest where it naturally stops, facing where its turn naturally stops,
/// in a time that depends on how fast it goes and turns and on nothing it is to do next. Its
/// motion and its turn each stop in their own time. From any start within its limits there is
/// one, and the next leg starts from its [`Brake::finish`].
///
/// [`Brake::quintic`] keeps the acceleration and yaw acceleration limits. Its speed passes its
/// limit by at most 4 - 2√2 = 1.17 times, and not at all if the start was not accelerating; its
/// yaw rate likewise. It goes no farther than (3/(2√2) + 3/8) v²/a = 1.44 v²/a from its start,
/// nor turns more than 1.44 ω²/α.
///
/// [`Brake::spline`] keeps the snap limit. Its jerk passes its limit by at most 4 - 2√2 times, and
/// only if the start had a snap; its acceleration by at most 1.44 j²/s, and only if the start had a
/// jerk or a snap. Its speed and how far it goes are bounded by what those add (see the crate's
/// README); from a velocity alone it keeps every limit and slows all the way. Its turn is the
/// quintic brake's.
#[derive(Debug, Clone, PartialEq)]
pub struct Brake {
    start: Pose,
    finish: Pose,
    /// Its way to a stop, one stretch after another; none if it was not moving.
    stretches: Vec<Stretch>,
    /// Its turn from the start's yaw: the yaw, its rate and its acceleration; none if it was not
    /// turning.
    turn: Option<[Bernstein<f64>; 3]>,
}

/// One stretch of a brake's way to a stop.
#[derive(Debug, Clone, PartialEq)]
struct Stretch {
    /// Seconds from the brake's start.
    began: f64,
    /// Where it begins, from where the brake started.
    from: DVec3,
    /// Where it is from `from`, and its rates: through acceleration, or through snap.
    rates: Vec<Bernstein<DVec3>>,
}

impl Stretch {
    fn duration(&self) -> f64 {
        self.rates[0].duration()
    }

    fn end(&self) -> DVec3 {
        self.from + self.rates[0].at(self.duration())
    }
}

impl Brake {
    /// The brake of the quintic and trapezoidal profiles, smooth through acceleration: its
    /// velocity is [`settle`]d from the start's velocity and acceleration, and its turn from its
    /// yaw rate and yaw acceleration. A jerk or a snap of the start it does not match.
    pub fn quintic(start: &Trajectory, limits: Limits) -> Result<Self, Error> {
        limits.check()?;
        check_start(
            start,
            &[(start.velocity, limits.max_speed), (start.acceleration, limits.max_acceleration)],
            limits,
        )?;
        let (velocity, acceleration) = (DVec3::from(start.velocity), DVec3::from(start.acceleration));
        let mut stretches = Vec::new();
        if let Some(velocity) = settle(velocity, acceleration, limits.max_speed, limits.max_acceleration) {
            let rates = vec![velocity.integral(DVec3::ZERO), velocity.clone(), velocity.derivative()];
            push(&mut stretches, rates);
        }
        Ok(Self::new(start, stretches, limits))
    }

    /// The brake of the spline profile, smooth through snap, in up to three steps, each kept by
    /// a curve whose bounds are derived. First its jerk is [`settle`]d from the start's jerk and
    /// snap. Then its acceleration falls from what that leaves to rest as 1 - S₅, S₅ the quintic
    /// smoothstep, whose rates peak at 15/8 and 10/√3 (see [`QuinticLeg`](crate::QuinticLeg)):
    /// over T ≥ 15/8 |a| / j and √(10/√3 |a| / s) its jerk and snap keep their limits. Then its
    /// velocity falls to rest as 1 - S₇, S₇ = 35u⁴ - 84u⁵ + 70u⁶ - 20u⁷, as flightstack brakes: S₇'
    /// = 140u³(1 - u)³ peaks halfway at 35/16, S₇'' = 420u²(1 - u)²(1 - 2u) at 84/(5√5) where
    /// (1 - 2u)² = 1/5, and S₇''' at 105/2 halfway, so over T ≥ 35/16 |v| / a, √(84/(5√5) |v| / j)
    /// and ∛(105/2 |v| / s) it keeps all three. Its turn is the quintic brake's.
    pub fn spline(start: &Trajectory, limits: Limits, spline: SplineLimits) -> Result<Self, Error> {
        limits.check()?;
        check_limits(&[spline.max_jerk, spline.max_snap])?;
        let rates = [
            (start.velocity, limits.max_speed),
            (start.acceleration, limits.max_acceleration),
            (start.jerk, spline.max_jerk),
            (start.snap, spline.max_snap),
        ];
        check_start(start, &rates, limits)?;
        let [velocity, acceleration, jerk, snap] = rates.map(|(rate, _)| DVec3::from(rate));
        let (mut velocity, mut acceleration) = (velocity, acceleration);
        let mut stretches = Vec::new();
        // Each stretch is built down from its highest curve, whose first control points are the
        // rates it starts with, so that it starts exactly as the last one ended.
        if let Some(jerk) = settle(jerk, snap, spline.max_jerk, spline.max_snap) {
            let accelerating = jerk.integral(acceleration);
            let moving = accelerating.integral(velocity);
            (velocity, acceleration) = (moving.at(moving.duration()), accelerating.at(accelerating.duration()));
            let snap = jerk.derivative();
            push(&mut stretches, vec![moving.integral(DVec3::ZERO), moving, accelerating, jerk, snap]);
        }
        let size = acceleration.length();
        let duration = (15.0 / 8.0 * size / spline.max_jerk).max((10.0 / 3f64.sqrt() * size / spline.max_snap).sqrt());
        if duration > 0.0 {
            let falling = Bernstein::new([[acceleration; 3], [DVec3::ZERO; 3]].concat(), duration);
            let moving = falling.integral(velocity);
            velocity = moving.at(duration);
            let jerk = falling.derivative();
            let snap = jerk.derivative();
            push(&mut stretches, vec![moving.integral(DVec3::ZERO), moving, falling, jerk, snap]);
        }
        let size = velocity.length();
        let duration = (35.0 / 16.0 * size / limits.max_acceleration)
            .max((84.0 / (5.0 * 5f64.sqrt()) * size / spline.max_jerk).sqrt())
            .max((52.5 * size / spline.max_snap).cbrt());
        if duration > 0.0 {
            let slowing = Bernstein::new([[velocity; 4], [DVec3::ZERO; 4]].concat(), duration);
            let acceleration = slowing.derivative();
            let jerk = acceleration.derivative();
            let snap = jerk.derivative();
            push(&mut stretches, vec![slowing.integral(DVec3::ZERO), slowing, acceleration, jerk, snap]);
        }
        Ok(Self::new(start, stretches, limits))
    }

    /// With its way to a stop, and its turn settled from the start's yaw rate and acceleration.
    fn new(start: &Trajectory, stretches: Vec<Stretch>, limits: Limits) -> Self {
        let turn = settle(start.yaw_rate, start.yaw_acceleration, limits.max_yaw_rate, limits.max_yaw_acceleration)
            .map(|rate| [rate.integral(0.0), rate.clone(), rate.derivative()]);
        let away = stretches.last().map_or(DVec3::ZERO, Stretch::end);
        let turned = turn.as_ref().map_or(0.0, |[yaw, ..]| yaw.at(yaw.duration()));
        let finish = Pose { position: (DVec3::from(start.position) + away).to_array(), yaw: start.yaw + turned };
        Self { start: Pose { position: start.position, yaw: start.yaw }, finish, stretches, turn }
    }

    /// Seconds from start to rest: the longer of its motion's and its turn's.
    pub fn duration(&self) -> f64 {
        let moving = self.stretches.last().map_or(0.0, |stretch| stretch.began + stretch.duration());
        let turning = self.turn.as_ref().map_or(0.0, |[yaw, ..]| yaw.duration());
        moving.max(turning)
    }

    /// Where it comes to rest: where the next leg starts from.
    pub fn finish(&self) -> Pose {
        self.finish
    }

    /// Where to be `elapsed` seconds after the brake began. After it ends, at rest at its end.
    pub fn sample(&self, elapsed: f64) -> Result<Trajectory, Error> {
        check_time(elapsed)?;
        let mut trajectory = self.finish.at_rest();
        // Less than the rounded sum is less than the exact sum, so the time into the stretch is
        // never before its start nor past its end.
        if let Some(stretch) = self.stretches.iter().find(|stretch| elapsed < stretch.began + stretch.duration()) {
            let time = elapsed - stretch.began;
            let rate = |order: usize| stretch.rates.get(order).map_or(DVec3::ZERO, |rate| rate.at(time)).to_array();
            trajectory.position =
                (DVec3::from(self.start.position) + stretch.from + stretch.rates[0].at(time)).to_array();
            (trajectory.velocity, trajectory.acceleration) = (rate(1), rate(2));
            (trajectory.jerk, trajectory.snap) = (rate(3), rate(4));
        }
        if let Some([yaw, rate, change]) = self.turn.as_ref().filter(|[yaw, ..]| elapsed < yaw.duration()) {
            trajectory.yaw = self.start.yaw + yaw.at(elapsed);
            (trajectory.yaw_rate, trajectory.yaw_acceleration) = (rate.at(elapsed), change.at(elapsed));
        }
        Ok(trajectory)
    }
}

/// A value and its rate brought to rest together: the cubic from `value`, changing at `rate`, to
/// zero with no rate, in Bernstein form `value`, `value + rate T/3`, 0, 0. None if both are zero.
///
/// A fraction u of the way through its time T it is x₀h₁ + x₁T h₂, with h₁ = (1 - u)²(1 + 2u)
/// falling from 1 to 0 and h₂ = u(1 - u)² ≥ 0: the smoothest stop, least ∫(x'')², whose end is
/// left free. Its rate is (x₀h₁' + x₁T h₂')/T, h₁' = -6u(1 - u), h₂' = (1 - u)(1 - 3u). With
/// k = |x₀|/T and m = |x₁|, the rate's size is at most 6u(1 - u)k + m|(1 - u)(1 - 3u)|: m at its
/// start, and a second peak (3k + m)²/(3(2k + m)) past u = 1/3, which keeps within `rate_limit`
/// L while k ≤ ((L - m) + √(L² + Lm))/3. That is 2L/3 with no rate to begin with, flightstack's
/// T = 1.5 |x₀| / L, and √2 L/3 at m = L. So T is the longer of |x₀|/k and, with no value to time
/// it by, m/L of the limits' own time, `value_limit`/L.
///
/// Its rate then keeps L. Its value is at most |x₀|h₁ + mT h₂, which with m T ≤ (3/√2)|x₀| peaks
/// at u = 3 - 2√2 at (4 - 2√2)|x₀|, and is no more than |x₀| when m = 0. It goes no farther than
/// T(|x₀|/2 + mT/12), at most (3/(2√2) + 3/8) times `value_limit`² / L.
fn settle<V: Value>(value: V, rate: V, value_limit: f64, rate_limit: f64) -> Option<Bernstein<V>> {
    let (size, change) = (value.size(), rate.size());
    let most = ((rate_limit - change) + (rate_limit * rate_limit + rate_limit * change).sqrt()) / 3.0;
    let duration = (size / most).max(change / rate_limit * value_limit / rate_limit);
    let points = vec![value, value + rate * (duration / 3.0), V::default(), V::default()];
    (duration > 0.0).then(|| Bernstein::new(points, duration))
}

/// Adds a stretch that begins where and when the last one ended.
fn push(stretches: &mut Vec<Stretch>, rates: Vec<Bernstein<DVec3>>) {
    let (began, from) = stretches.last().map_or((0.0, DVec3::ZERO), |last| (last.began + last.duration(), last.end()));
    stretches.push(Stretch { began, from, rates });
}

/// How far past a limit a start may be and still be within it: rounding, as of a leg's own
/// sample at its peak, and nothing more.
const ROUNDING: f64 = 1e-9;

/// Whether a brake can start from `start`: every number finite, and each of `rates` within its
/// limit, as are its yaw rate and acceleration.
fn check_start(start: &Trajectory, rates: &[([f64; 3], f64)], limits: Limits) -> Result<(), Error> {
    let pose = Pose { position: start.position, yaw: start.yaw };
    let turning = [(start.yaw_rate, limits.max_yaw_rate), (start.yaw_acceleration, limits.max_yaw_acceleration)];
    let finite = rates.iter().all(|(rate, _)| rate.iter().all(|value| value.is_finite()))
        && turning.iter().all(|(rate, _)| rate.is_finite());
    if !pose.is_finite() || !finite {
        return Err(Error::NotFinite);
    }
    let beyond = rates.iter().any(|(rate, limit)| DVec3::from(*rate).length() > limit * (1.0 + ROUNDING))
        || turning.iter().any(|(rate, limit)| rate.abs() > limit * (1.0 + ROUNDING));
    if beyond {
        return Err(Error::StartBeyondLimits);
    }
    Ok(())
}
