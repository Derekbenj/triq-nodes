//! Every kind of leg, over many pseudo-random ones: it starts and ends where it was told, each
//! of its rates is the derivative of what it is the rate of, and it keeps its limits.
use triq_algorithm_path_managers::{
    Limits, Pose, QuinticLeg, SplineLeg, SplineLimits, TrapezoidalLeg, nearest_heading,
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
    // A step of a millionth of the leg: its error is about step² × the next derivative, and
    // rounding adds about 1e-16 × the value / step, both far under the tolerance.
    let step = duration * 1e-6;
    let near_join = |time: f64| joins.iter().any(|join| (time - join).abs() < 2.0 * step);
    let close = |numeric: f64, reported: f64| (numeric - reported).abs() <= 1e-6 * (1.0 + reported.abs());
    for hundredth in 1..100 {
        let time = duration * f64::from(hundredth) / 100.0;
        if near_join(time) {
            continue;
        }
        let (before, now, after) = (sample(time - step), sample(time), sample(time + step));
        let rate = |before: f64, after: f64| (after - before) / (2.0 * step);
        for axis in 0..3 {
            let pairs = [
                (before.position, after.position, now.velocity),
                (before.velocity, after.velocity, now.acceleration),
                (before.acceleration, after.acceleration, now.jerk),
                (before.jerk, after.jerk, now.snap),
            ];
            for (order, (before, after, reported)) in pairs.into_iter().enumerate().take(if snap { 4 } else { 2 }) {
                let numeric = rate(before[axis], after[axis]);
                assert!(
                    close(numeric, reported[axis]),
                    "derivative {} at {time} of {duration} s: {numeric} by differences, {} reported",
                    order + 1,
                    reported[axis]
                );
            }
        }
        assert!(close(rate(before.yaw, after.yaw), now.yaw_rate), "yaw rate at {time}: {now:?}");
        assert!(close(rate(before.yaw_rate, after.yaw_rate), now.yaw_acceleration), "yaw acceleration at {time}");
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
        rest_to_rest(start, finish, leg.finish(), leg.duration(), sample);
        rates_are_derivatives(leg.duration(), sample, &[], true);
        keeps_limits(leg.duration(), sample, limits, Some(spline));
    }
}
