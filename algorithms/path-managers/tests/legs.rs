//! Every kind of leg, over many pseudo-random ones: it starts and ends where it was told, each
//! of its rates is the derivative of what it is the rate of, and it keeps its limits.
use triq_algorithm_path_managers::{
    Brake, Limits, Pose, QuinticLeg, SplineLeg, SplineLimits, TrapezoidalLeg, nearest_heading,
};
use triq_message_types::Trajectory;

/// How many legs of each kind are tried.
const LEGS: u64 = 300;

/// SplitMix64, from a fixed seed: every run tries the same legs.
struct Random(u64);

impl Random {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.unit()
    }

    /// Spread evenly in its logarithm, so that small and large are both common.
    fn spread(&mut self, low: f64, high: f64) -> f64 {
        (low.ln() + (high.ln() - low.ln()) * self.unit()).exp()
    }

    /// Somewhere within 30 m of the origin and up to 20 m high, facing any way, on any branch.
    fn pose(&mut self) -> Pose {
        Pose {
            position: [self.between(-30.0, 30.0), self.between(-30.0, 30.0), self.between(-20.0, 0.0)],
            yaw: self.between(-10.0, 10.0),
        }
    }

    /// A start and a finish: a third of them a turn where it stands, a third with no turn.
    fn way(&mut self, number: u64) -> (Pose, Pose) {
        let (start, mut finish) = (self.pose(), self.pose());
        match number % 3 {
            0 => finish.position = start.position,
            1 => finish.yaw = start.yaw,
            _ => {}
        }
        (start, finish)
    }

    /// Pointing any way, of any length up to `largest`; one time in five, `largest` itself.
    fn vector(&mut self, largest: f64) -> [f64; 3] {
        let way = [self.between(-1.0, 1.0), self.between(-1.0, 1.0), self.between(-1.0, 1.0)];
        let scale = if self.unit() < 0.2 { largest } else { largest * self.unit() } / length(way);
        way.map(|value| value * scale)
    }

    fn limits(&mut self) -> Limits {
        Limits {
            max_speed: self.spread(0.2, 8.0),
            max_acceleration: self.spread(0.2, 8.0),
            max_yaw_rate: self.spread(0.05, 3.0),
            max_yaw_acceleration: self.spread(0.05, 3.0),
        }
    }
}

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn distance(start: Pose, finish: Pose) -> f64 {
    length(std::array::from_fn(|axis| finish.position[axis] - start.position[axis]))
}

/// The turn the short way from `start` to `finish`.
fn turn(start: Pose, finish: Pose) -> f64 {
    nearest_heading(start.yaw, finish.yaw).unwrap() - start.yaw
}

/// It starts exactly at `start`, still, and ends exactly at `finish`, at rest, its yaw turned the
/// short way; its yaw never turns back on the way. A trapezoid starts at full acceleration.
fn rest_to_rest(start: Pose, finish: Pose, end: Pose, duration: f64, sample: impl Fn(f64) -> Trajectory) {
    let (first, last) = (sample(0.0), sample(duration));
    assert_eq!((first.position, first.yaw), (start.position, start.yaw));
    assert_eq!((first.velocity, first.yaw_rate), ([0.0; 3], 0.0));
    assert_eq!(last, Trajectory { position: finish.position, yaw: end.yaw, ..Trajectory::default() });
    assert_eq!((end.position, end.yaw), (finish.position, nearest_heading(start.yaw, finish.yaw).unwrap()));
    let way = turn(start, finish).signum();
    let mut previous = start.yaw;
    for step in 0..=200 {
        let yaw = sample(duration * f64::from(step) / 200.0).yaw;
        assert!(way * (yaw - previous) >= 0.0, "its yaw turned back to {yaw} from {previous}");
        previous = yaw;
    }
}

/// Each rate is the derivative of what it is the rate of, by central differences at times
/// spread through the leg, away from `joins`, where an acceleration may jump. With `snap`, also
/// jerk and snap; without, both are zero.
fn rates_are_derivatives(duration: f64, sample: impl Fn(f64) -> Trajectory, joins: &[f64], snap: bool) {
    // A step of a millionth of the leg: its error is about step² × the next derivative, far under
    // the tolerance, and rounding adds a few epsilon × the value / step, which is allowed for: a
    // brake under a tiny snap limit can last hours and go far.
    let step = duration * 1e-6;
    let near_join = |time: f64| joins.iter().any(|join| (time - join).abs() < 2.0 * step);
    let rate = |before: f64, after: f64| (after - before) / (2.0 * step);
    let close = |before: f64, after: f64, reported: f64| {
        let rounding = 4.0 * f64::EPSILON * before.abs().max(after.abs()) / step;
        (rate(before, after) - reported).abs() <= 1e-6 * (1.0 + reported.abs()) + rounding
    };
    for hundredth in 1..100 {
        let time = duration * f64::from(hundredth) / 100.0;
        if near_join(time) {
            continue;
        }
        let (before, now, after) = (sample(time - step), sample(time), sample(time + step));
        for axis in 0..3 {
            let pairs = [
                (before.position, after.position, now.velocity),
                (before.velocity, after.velocity, now.acceleration),
                (before.acceleration, after.acceleration, now.jerk),
                (before.jerk, after.jerk, now.snap),
            ];
            for (order, (before, after, reported)) in pairs.into_iter().enumerate().take(if snap { 4 } else { 2 }) {
                assert!(
                    close(before[axis], after[axis], reported[axis]),
                    "derivative {} at {time} of {duration} s: {} by differences, {} reported",
                    order + 1,
                    rate(before[axis], after[axis]),
                    reported[axis]
                );
            }
        }
        assert!(close(before.yaw, after.yaw, now.yaw_rate), "yaw rate at {time}: {now:?}");
        assert!(close(before.yaw_rate, after.yaw_rate, now.yaw_acceleration), "yaw acceleration at {time}");
        if !snap {
            assert_eq!((now.jerk, now.snap), ([0.0; 3], [0.0; 3]));
        }
    }
}

/// Sampled finely, it never passes `limits`, nor jerk or snap if it has them, and nothing it
/// reports jumps between neighbouring samples by more than its limits allow.
fn keeps_limits(duration: f64, sample: impl Fn(f64) -> Trajectory, limits: Limits, spline: Option<SplineLimits>) {
    const STEPS: u32 = 2000;
    let within = |value: f64, limit: f64| value <= limit * (1.0 + 1e-12);
    let samples: Vec<Trajectory> =
        (0..=STEPS).map(|step| sample(duration * f64::from(step) / f64::from(STEPS))).collect();
    for s in &samples {
        assert!(within(length(s.velocity), limits.max_speed), "{s:?} within {limits:?}");
        assert!(within(length(s.acceleration), limits.max_acceleration), "{s:?} within {limits:?}");
        assert!(within(s.yaw_rate.abs(), limits.max_yaw_rate), "{s:?} within {limits:?}");
        assert!(within(s.yaw_acceleration.abs(), limits.max_yaw_acceleration), "{s:?} within {limits:?}");
        if let Some(spline) = spline {
            assert!(within(length(s.jerk), spline.max_jerk) && within(length(s.snap), spline.max_snap), "{s:?}");
        }
    }
    let interval = duration / f64::from(STEPS);
    for pair in samples.windows(2) {
        let (now, next) = (pair[0], pair[1]);
        let moved = length(std::array::from_fn(|axis| next.position[axis] - now.position[axis]));
        assert!(moved <= limits.max_speed * interval * (1.0 + 1e-9) + 1e-12, "jumped {moved} m in {interval} s");
        let turned = (next.yaw - now.yaw).abs();
        assert!(turned <= limits.max_yaw_rate * interval * (1.0 + 1e-9) + 1e-12, "turned {turned} in {interval} s");
    }
}

#[test]
fn quintic_legs() {
    let mut random = Random(1);
    for number in 0..LEGS {
        let ((start, finish), limits) = (random.way(number), random.limits());
        let leg = QuinticLeg::new(start, finish, limits).unwrap();
        let sample = |time: f64| leg.sample(time).unwrap();
        rest_to_rest(start, finish, leg.finish(), leg.duration(), sample);
        rates_are_derivatives(leg.duration(), sample, &[], false);
        keeps_limits(leg.duration(), sample, limits, None);
    }
}

#[test]
fn trapezoidal_legs() {
    let mut random = Random(3);
    let (mut short, mut long) = (0, 0);
    for number in 0..LEGS {
        let ((start, finish), limits) = (random.way(number), random.limits());
        let leg = TrapezoidalLeg::new(start, finish, limits).unwrap();
        // The fraction of the way along s may change no faster than either its line or its turn
        // allows, nor speed up harder. It peaks at that rate, or halfway if it gets there first,
        // where rate² = acceleration; speeding up and slowing down each take `ramp`, and between
        // them cover peak × ramp of the way, and it cruises the rest.
        let (line, turned) = (distance(start, finish), turn(start, finish).abs());
        let most = |along: f64, round: f64| (along / line).min(round / turned);
        let (rate, change) =
            (most(limits.max_speed, limits.max_yaw_rate), most(limits.max_acceleration, limits.max_yaw_acceleration));
        let peak = rate.min(change.sqrt());
        let ramp = peak / change;
        let duration = 2.0 * ramp + (1.0 - peak * ramp) / peak;
        assert!((leg.duration() - duration).abs() <= 1e-9 * duration, "{} s, not {duration} s", leg.duration());
        if peak < rate {
            short += 1;
        } else {
            long += 1;
        }
        let sample = |time: f64| leg.sample(time).unwrap();
        rest_to_rest(start, finish, leg.finish(), leg.duration(), sample);
        rates_are_derivatives(leg.duration(), sample, &[ramp, duration - ramp], false);
        keeps_limits(leg.duration(), sample, limits, None);
    }
    assert!(short > 30 && long > 30, "{short} short legs and {long} long ones");
}

#[test]
fn spline_legs_rest_to_rest_are_always_found() {
    let mut random = Random(5);
    for number in 0..LEGS {
        let ((start, finish), limits) = (random.way(number), random.limits());
        let spline = SplineLimits { max_jerk: random.spread(0.05, 50.0), max_snap: random.spread(0.05, 500.0) };
        // Rest to rest, every rate falls as the duration grows, so that one is always found.
        let leg = SplineLeg::new(start, finish, limits, spline).unwrap();
        let sample = |time: f64| leg.sample(time).unwrap();
        // Its tightest limit is reached exactly where its rate peaks: S' and S''' halfway, S'' where
        // 1 - 2u = 1/√7, and S'''' where (1 - 2u)² = (30 - √480)/70.
        if leg.duration() > 0.0 {
            let x = ((30.0 - 480f64.sqrt()) / 70.0).sqrt();
            let [half, accelerating, snapping] =
                [0.5, (1.0 - 1.0 / 7f64.sqrt()) / 2.0, (1.0 - x) / 2.0].map(|u| sample(u * leg.duration()));
            let reached = [
                length(half.velocity) / limits.max_speed,
                length(accelerating.acceleration) / limits.max_acceleration,
                length(half.jerk) / spline.max_jerk,
                length(snapping.snap) / spline.max_snap,
                half.yaw_rate.abs() / limits.max_yaw_rate,
                accelerating.yaw_acceleration.abs() / limits.max_yaw_acceleration,
            ];
            let tightest = reached.into_iter().fold(0.0, f64::max);
            assert!((tightest - 1.0).abs() < 1e-9, "it reaches {tightest} of its tightest limit: {reached:?}");
        }
        rest_to_rest(start, finish, leg.finish(), leg.duration(), sample);
        rates_are_derivatives(leg.duration(), sample, &[], true);
        keeps_limits(leg.duration(), sample, limits, Some(spline));
    }
}

/// 3/√2: at full acceleration, a brake's time is this over its acceleration limit for each m/s.
const K: f64 = 3.0 / std::f64::consts::SQRT_2;
/// 4 - 2√2: the most a brake's speed passes its limit by, as a share of it.
const F: f64 = 4.0 - 2.0 * std::f64::consts::SQRT_2;
/// 3/(2√2) + 3/8: the farthest a brake goes, in its speed limit squared over its acceleration limit.
const R: f64 = 3.0 / (2.0 * std::f64::consts::SQRT_2) + 3.0 / 8.0;

/// How long a brake takes to bring a value of size `value` changing at `rate` to rest, with
/// limits on each: the longer of |value|/k, k the most for which the rate's second peak
/// (3k + m)²/(3(2k + m)) stays within its limit with m = |rate|, and |rate| over its limit of the
/// limits' own time.
fn settle(value: f64, rate: f64, value_limit: f64, rate_limit: f64) -> f64 {
    let most = ((rate_limit - rate) + (rate_limit * rate_limit + rate_limit * rate).sqrt()) / 3.0;
    (value / most).max(rate / rate_limit * value_limit / rate_limit)
}

fn add(a: [f64; 3], b: [f64; 3], times: f64) -> [f64; 3] {
    std::array::from_fn(|axis| a[axis] + times * b[axis])
}

/// A start within `limits`: one in three moving alone, one turning and speeding up as well, and
/// one with a jerk and a snap within `spline` too, if there is one.
fn start_within(random: &mut Random, number: u64, limits: Limits, spline: Option<SplineLimits>) -> Trajectory {
    let from = random.pose();
    let mut start = Trajectory { position: from.position, yaw: from.yaw, ..Trajectory::default() };
    start.velocity = random.vector(limits.max_speed);
    if !number.is_multiple_of(3) {
        start.acceleration = random.vector(limits.max_acceleration);
        start.yaw_rate = random.between(-1.0, 1.0) * limits.max_yaw_rate;
        start.yaw_acceleration = random.between(-1.0, 1.0) * limits.max_yaw_acceleration;
    }
    if let (2, Some(spline)) = (number % 3, spline) {
        start.jerk = random.vector(spline.max_jerk);
        start.snap = random.vector(spline.max_snap);
    }
    start
}

/// It leaves as `start` was moving, through acceleration and through snap if `snap`, and ends at
/// rest where it says it does.
fn brakes_from(start: Trajectory, finish: Pose, duration: f64, sample: impl Fn(f64) -> Trajectory, snap: bool) {
    let first = sample(0.0);
    assert_eq!((first.position, first.yaw), (start.position, start.yaw));
    let close = |actual: f64, expected: f64| (actual - expected).abs() <= 1e-12 * (1.0 + expected.abs());
    let mut pairs = vec![(first.velocity, start.velocity), (first.acceleration, start.acceleration)];
    if snap {
        pairs.extend([(first.jerk, start.jerk), (first.snap, start.snap)]);
    }
    for (actual, expected) in pairs {
        assert!((0..3).all(|axis| close(actual[axis], expected[axis])), "{first:?} left {start:?}");
    }
    assert!(close(first.yaw_rate, start.yaw_rate) && close(first.yaw_acceleration, start.yaw_acceleration));
    let last = sample(duration);
    assert_eq!(last, Trajectory { position: finish.position, yaw: finish.yaw, ..Trajectory::default() });
}

/// The largest of each over the brake, and how far it went from where it started: speed,
/// acceleration, jerk, snap, yaw rate, yaw acceleration, distance, turn.
fn reached(start: Trajectory, duration: f64, sample: impl Fn(f64) -> Trajectory) -> [f64; 8] {
    let mut most = [0.0f64; 8];
    for step in 0..=4000 {
        let s = sample(duration * f64::from(step) / 4000.0);
        let away = length(std::array::from_fn(|axis| s.position[axis] - start.position[axis]));
        let rates = [
            length(s.velocity),
            length(s.acceleration),
            length(s.jerk),
            length(s.snap),
            s.yaw_rate.abs(),
            s.yaw_acceleration.abs(),
            away,
            (s.yaw - start.yaw).abs(),
        ];
        for (most, rate) in most.iter_mut().zip(rates) {
            *most = most.max(rate);
        }
    }
    most
}

fn within(value: f64, bound: f64) -> bool {
    value <= bound * (1.0 + 1e-9) + 1e-12
}

#[test]
fn quintic_brakes_are_found_from_every_start_within_limits_and_keep_what_they_say() {
    let mut random = Random(7);
    for number in 0..LEGS {
        let limits = random.limits();
        let start = start_within(&mut random, number, limits, None);
        let brake = Brake::quintic(&start, limits).unwrap();
        let sample = |time: f64| brake.sample(time).unwrap();
        let (speed, acceleration) = (length(start.velocity), length(start.acceleration));
        // Its motion and its turn each settle in their own time, and it lasts the longer.
        let moving = settle(speed, acceleration, limits.max_speed, limits.max_acceleration);
        let turning = settle(
            start.yaw_rate.abs(),
            start.yaw_acceleration.abs(),
            limits.max_yaw_rate,
            limits.max_yaw_acceleration,
        );
        assert!((brake.duration() - moving.max(turning)).abs() <= 1e-9 * brake.duration(), "{start:?}");
        brakes_from(start, brake.finish(), brake.duration(), sample, false);
        rates_are_derivatives(brake.duration(), sample, &[moving, turning], false);
        let [fastest, hardest, .., turn_rate, turn_acceleration, away, turned] =
            reached(start, brake.duration(), sample);
        // It keeps its acceleration limits. Its speed may pass its limit by F, never if it was
        // not accelerating; it goes no farther than R v²/a, nor turns more than R ω²/α.
        assert!(within(hardest, limits.max_acceleration), "{hardest} from {start:?}");
        assert!(within(turn_acceleration, limits.max_yaw_acceleration), "{turn_acceleration} from {start:?}");
        assert!(within(fastest, F * limits.max_speed) && within(turn_rate, F * limits.max_yaw_rate), "{start:?}");
        if acceleration == 0.0 {
            assert!(within(fastest, speed), "{fastest} from {start:?}");
        }
        assert!(within(away, R * limits.max_speed.powi(2) / limits.max_acceleration), "{away} from {start:?}");
        assert!(within(turned, R * limits.max_yaw_rate.powi(2) / limits.max_yaw_acceleration), "{turned}");
    }
}

#[test]
fn spline_brakes_are_found_from_every_start_within_limits_and_keep_what_they_say() {
    let mut random = Random(9);
    for number in 0..LEGS {
        let limits = random.limits();
        let spline = SplineLimits { max_jerk: random.spread(0.05, 50.0), max_snap: random.spread(0.05, 500.0) };
        let start = start_within(&mut random, number, limits, Some(spline));
        let brake = Brake::spline(&start, limits, spline).unwrap();
        let sample = |time: f64| brake.sample(time).unwrap();
        let (vmax, amax, jmax, smax) = (limits.max_speed, limits.max_acceleration, spline.max_jerk, spline.max_snap);
        // First its jerk, a cubic from its start's jerk and snap to rest, which leaves it
        // accelerating by T(j/2 + sT/12) more and moving by aT + T²(0.35 j + 0.05 sT) more: the
        // cubic's first and second integrals. Then its acceleration, as 1 - S₅, whose rates peak at
        // 15/8 and 10/√3, adding a T/2 to its velocity; then its velocity, as 1 - S₇, whose rates
        // peak at 35/16, 84/(5√5) and 105/2.
        let (jerk, snap) = (start.jerk, start.snap);
        let first = settle(length(jerk), length(snap), jmax, smax);
        let accelerating = std::array::from_fn(|axis| first * (jerk[axis] / 2.0 + snap[axis] * first / 12.0));
        let accelerating = add(start.acceleration, accelerating, 1.0);
        let gained = std::array::from_fn(|axis| first * first * (0.35 * jerk[axis] + 0.05 * snap[axis] * first));
        let moving = add(add(start.velocity, start.acceleration, first), gained, 1.0);
        let a = length(accelerating);
        let second = (15.0 / 8.0 * a / jmax).max((10.0 / 3f64.sqrt() * a / smax).sqrt());
        let moving = length(add(moving, accelerating, second / 2.0));
        let third = (35.0 / 16.0 * moving / amax)
            .max((84.0 / (5.0 * 5f64.sqrt()) * moving / jmax).sqrt())
            .max((52.5 * moving / smax).cbrt());
        let turning = settle(
            start.yaw_rate.abs(),
            start.yaw_acceleration.abs(),
            limits.max_yaw_rate,
            limits.max_yaw_acceleration,
        );
        let stopped = first + second + third;
        assert!((brake.duration() - stopped.max(turning)).abs() <= 1e-9 * brake.duration(), "{start:?}");
        brakes_from(start, brake.finish(), brake.duration(), sample, true);
        rates_are_derivatives(brake.duration(), sample, &[first, first + second, stopped, turning], true);
        // It keeps its snap limit. Its jerk passes its limit by F at most, and only with a snap
        // to begin with; its acceleration passes by R j²/s at most, and only with a jerk or a snap.
        // Its speed is at most the start's limit plus what those add, and its distance what that
        // speed goes over the three steps' longest times.
        let [fastest, hardest, jerkiest, snappiest, turn_rate, turn_acceleration, away, turned] =
            reached(start, brake.duration(), sample);
        let most_acceleration = amax + R * jmax * jmax / smax;
        let longest = [
            K * jmax / smax,
            (15.0 / 8.0 * most_acceleration / jmax).max((10.0 / 3f64.sqrt() * most_acceleration / smax).sqrt()),
        ];
        let fastest_allowed = vmax + most_acceleration * (longest[0] + longest[1] / 2.0);
        let slowing = (35.0 / 16.0 * fastest_allowed / amax)
            .max((84.0 / (5.0 * 5f64.sqrt()) * fastest_allowed / jmax).sqrt())
            .max((52.5 * fastest_allowed / smax).cbrt());
        assert!(within(snappiest, smax), "{snappiest} from {start:?}");
        assert!(within(jerkiest, if snap == [0.0; 3] { jmax } else { F * jmax }), "{jerkiest} from {start:?}");
        let unwinding = jerk != [0.0; 3] || snap != [0.0; 3];
        assert!(within(hardest, if unwinding { most_acceleration } else { amax }), "{hardest} from {start:?}");
        assert!(within(fastest, fastest_allowed), "{fastest} from {start:?}");
        if start.acceleration == [0.0; 3] && !unwinding {
            assert!(within(fastest, length(start.velocity)), "{fastest} from {start:?}");
        }
        assert!(within(away, fastest_allowed * (longest[0] + longest[1] + slowing / 2.0)), "{away} from {start:?}");
        assert!(within(turn_acceleration, limits.max_yaw_acceleration) && within(turn_rate, F * limits.max_yaw_rate));
        assert!(within(turned, R * limits.max_yaw_rate.powi(2) / limits.max_yaw_acceleration), "{turned}");
    }
}
