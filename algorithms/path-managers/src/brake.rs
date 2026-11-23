//! A moving start brought to rest where it naturally stops.
use crate::bernstein::Bernstein;
use crate::error::check_time;
use crate::pose::is_negligible;
use crate::{Error, Limits, Pose, SplineLimits};
use glam::DVec3;
use triq_message_types::Trajectory;

/// A moving start brought to rest where it naturally stops, facing where its turn naturally stops,
/// in a time that depends on how fast it goes and turns and on nothing it is to do next. Its motion
/// and its turn each stop in their own time, and the next leg starts from its [`Brake::finish`].
///
/// It hands over from what its profile's legs keep continuous, and no more: what it does not match
/// jumps at the hand-over to rest, by the start's own value. It never refuses a finite start: a
/// start beyond a limit brakes with its own value for that limit.
///
/// Its turn, for either profile, comes from the yaw rate alone: its yaw rate falls as
/// 1 - 3u² + 2u³, whose rate 6u(1 - u) peaks at 1.5 halfway, over 1.5 |r| / α. It turns no faster
/// than it started, never back, and 0.75 r²/α round. Its yaw acceleration jumps to rest at the
/// hand-over, by no more than the start's.
#[derive(Debug, Clone, PartialEq)]
pub struct Brake {
    start: Pose,
    finish: Pose,
    /// Its way to a stop, one stretch after another; none if it was not moving.
    stretches: Vec<Stretch>,
    /// Its turn from the start's yaw, then the turn's rate and acceleration; none if it was not
    /// turning.
    turn: Option<[Bernstein<f64>; 3]>,
}

/// One stretch of a brake's way to a stop.
#[derive(Debug, Clone, PartialEq)]
struct Stretch {
    /// Seconds from the brake's start: when it begins, and when it ends and the next begins.
    began: f64,
    ends: f64,
    /// Where it begins, from where the brake started.
    from: DVec3,
    /// Where it is, from `from`.
    position: Bernstein<DVec3>,
    /// Its velocity and acceleration, and for a spline's brake its jerk and snap.
    rates: Vec<Bernstein<DVec3>>,
}

impl Brake {
    /// The brake of the quintic and trapezoidal profiles, whose legs keep their velocity continuous
    /// and not always their acceleration. It hands over from the velocity v alone: its velocity
    /// falls as 1 - 3u² + 2u³, a cubic, whose rate 6u(1 - u) peaks at 1.5 halfway, over the time
    /// 1.5 |v| / a at which its acceleration reaches its limit there, as flightstack brakes.
    ///
    /// It never goes faster than it started, nor back, and keeps the acceleration limit. It goes
    /// on v T/2, the cubic's integral being 1/2: 0.75 v |v| / a. Its acceleration jumps to rest at
    /// the hand-over, by no more than the start's. Its turn is as the type says.
    pub fn cubic(start: &Trajectory, limits: Limits) -> Result<Self, Error> {
        limits.check()?;
        check_start(start, &[start.velocity])?;
        let mut stretches = Vec::new();
        let velocity = DVec3::from(start.velocity);
        if !is_negligible(velocity.length(), 0.0) {
            let duration = 1.5 * velocity.length() / limits.max_acceleration;
            let slowing = Bernstein::new(vec![velocity, velocity, DVec3::ZERO, DVec3::ZERO], duration);
            let acceleration = slowing.derivative();
            push(&mut stretches, slowing, vec![acceleration]);
        }
        Ok(Self::new(start, stretches, limits))
    }

    /// The brake of the spline profile, whose legs keep their acceleration continuous too. It
    /// hands over from the velocity and the acceleration, in two stretches, each as short as its
    /// limits allow and smooth through snap.
    ///
    /// First its acceleration falls to rest as 1 - S₅, S₅ = 10u³ - 15u⁴ + 6u⁵ the quintic
    /// smoothstep, whose rates peak at 15/8 and 10/√3 (see [`QuinticLeg`](crate::QuinticLeg)): over
    /// T₁ = max(15/8 |a| / j, √(10/√3 |a| / s)) its jerk and snap keep their limits. Its velocity
    /// gains a T₁/2 meanwhile, and it goes on v T₁ + a T₁² × 5/14, the first and second integrals
    /// of 1 - S₅ being 1/2 and 5/14. Then its velocity falls to rest as 1 - S₇,
    /// S₇ = 35u⁴ - 84u⁵ + 70u⁶ - 20u⁷, as flightstack's spline brake: S₇' = 140u³(1 - u)³ peaks
    /// halfway at 35/16, S₇'' = 420u²(1 - u)²(1 - 2u) at 84/(5√5) where (1 - 2u)² = 1/5, and S₇'''
    /// at 105/2 halfway, so over the longest of 35/16 |v| / a, √(84/(5√5) |v| / j) and
    /// ∛(105/2 |v| / s) it keeps all three, going on v T₂/2.
    ///
    /// It keeps the jerk and snap limits, and the acceleration limit but for a start beyond it.
    /// Its speed passes its start's only by what the start's acceleration adds while it is
    /// brought to rest, |a| T₁/2: from a start within its limits, by no more than 15a²/16j or
    /// (a/2)√(10a/(√3 s)), the larger. Its jerk and snap jump to rest at the hand-over, by no more
    /// than the start's. Its turn is as the type says.
    pub fn spline(start: &Trajectory, limits: Limits, spline: SplineLimits) -> Result<Self, Error> {
        limits.check()?;
        spline.check()?;
        check_start(start, &[start.velocity, start.acceleration])?;
        let mut stretches = Vec::new();
        let (mut velocity, acceleration) = (DVec3::from(start.velocity), DVec3::from(start.acceleration));
        // Each stretch is built down from its highest curve, whose first control points are the
        // rates it starts with, so that it starts exactly as the last one ended.
        let size = acceleration.length();
        if !is_negligible(size, 0.0) {
            let duration =
                (15.0 / 8.0 * size / spline.max_jerk).max((10.0 / 3f64.sqrt() * size / spline.max_snap).sqrt());
            let falling = Bernstein::new([[acceleration; 3], [DVec3::ZERO; 3]].concat(), duration);
            let moving = falling.integral(velocity);
            velocity = moving.at(duration);
            let jerk = falling.derivative();
            let snap = jerk.derivative();
            push(&mut stretches, moving, vec![falling, jerk, snap]);
        }
        let size = velocity.length();
        if !is_negligible(size, 0.0) {
            let duration = (35.0 / 16.0 * size / limits.max_acceleration)
                .max((84.0 / (5.0 * 5f64.sqrt()) * size / spline.max_jerk).sqrt())
                .max((52.5 * size / spline.max_snap).cbrt());
            let slowing = Bernstein::new([[velocity; 4], [DVec3::ZERO; 4]].concat(), duration);
            let acceleration = slowing.derivative();
            let jerk = acceleration.derivative();
            let snap = jerk.derivative();
            push(&mut stretches, slowing, vec![acceleration, jerk, snap]);
        }
        Ok(Self::new(start, stretches, limits))
    }

    /// With its way to a stop, and its turn brought to rest from the start's yaw rate.
    fn new(start: &Trajectory, stretches: Vec<Stretch>, limits: Limits) -> Self {
        let rate = start.yaw_rate;
        let turn = (!is_negligible(rate.abs(), 0.0)).then(|| {
            let slowing = Bernstein::new(vec![rate, rate, 0.0, 0.0], 1.5 * rate.abs() / limits.max_yaw_acceleration);
            [slowing.integral(0.0), slowing.clone(), slowing.derivative()]
        });
        let away = stretches.last().map_or(DVec3::ZERO, Stretch::end);
        let turned = turn.as_ref().map_or(0.0, |[yaw, ..]| yaw.at(yaw.duration()));
        let finish = Pose { position: (DVec3::from(start.position) + away).to_array(), yaw: start.yaw + turned };
        Self { start: Pose { position: start.position, yaw: start.yaw }, finish, stretches, turn }
    }

    /// Seconds from start to rest: the longer of its motion's and its turn's.
    pub fn duration(&self) -> f64 {
        let moving = self.stretches.last().map_or(0.0, |stretch| stretch.ends);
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
        // The first stretch it has not passed. Past the last one's end, it is at or past where this
        // one began, which is that end, and so never before it.
        if let Some(stretch) = self.stretches.iter().find(|stretch| elapsed < stretch.ends) {
            let time = elapsed - stretch.began;
            let rate = |order: usize| stretch.rates.get(order).map_or(DVec3::ZERO, |rate| rate.at(time)).to_array();
            trajectory.position =
                (DVec3::from(self.start.position) + stretch.from + stretch.position.at(time)).to_array();
            (trajectory.velocity, trajectory.acceleration) = (rate(0), rate(1));
            (trajectory.jerk, trajectory.snap) = (rate(2), rate(3));
        }
        if let Some([yaw, rate, change]) = self.turn.as_ref().filter(|[yaw, ..]| elapsed < yaw.duration()) {
            trajectory.yaw = self.start.yaw + yaw.at(elapsed);
            (trajectory.yaw_rate, trajectory.yaw_acceleration) = (rate.at(elapsed), change.at(elapsed));
        }
        Ok(trajectory)
    }
}

impl Stretch {
    /// Where it ends, from where the brake started.
    fn end(&self) -> DVec3 {
        self.from + self.position.at(self.position.duration())
    }
}

/// Adds a stretch, whose `velocity` and higher `rates` are given, beginning where and when the last
/// one ended.
fn push(stretches: &mut Vec<Stretch>, velocity: Bernstein<DVec3>, higher: Vec<Bernstein<DVec3>>) {
    let (began, from) = stretches.last().map_or((0.0, DVec3::ZERO), |last| (last.ends, last.end()));
    let position = velocity.integral(DVec3::ZERO);
    let ends = began + position.duration();
    let rates = [vec![velocity], higher].concat();
    stretches.push(Stretch { began, ends, from, position, rates });
}

/// Whether a brake can start from `start`: where it is, which way it faces, its yaw rate and each
/// of `rates` finite.
fn check_start(start: &Trajectory, rates: &[[f64; 3]]) -> Result<(), Error> {
    let pose = Pose { position: start.position, yaw: start.yaw };
    let finite = rates.iter().flatten().all(|value| value.is_finite()) && start.yaw_rate.is_finite();
    if !pose.is_finite() || !finite {
        return Err(Error::NotFinite);
    }
    Ok(())
}
