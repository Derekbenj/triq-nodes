//! Every kind of leg, over many pseudo-random ones: it starts and ends where it was told, each
//! of its rates is the derivative of what it is the rate of, and it keeps its limits.
use triq_algorithm_path_managers::{
    Error, LinearLeg, Pose, QuinticLeg, QuinticTransition, SplineLeg, SplineLimits, TrapezoidalLeg, nearest_heading,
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

    /// Pointing any way, of any length up to `largest`.
    fn vector(&mut self, largest: f64) -> [f64; 3] {
        let way = [self.between(-1.0, 1.0), self.between(-1.0, 1.0), self.between(-1.0, 1.0)];
        let scale = largest * self.unit() / length(way);
        way.map(|value| value * scale)
    }

    /// Somewhere within 30 m of the origin and up to 20 m high, facing any way, on any branch.
    fn pose(&mut self) -> Pose {
        Pose {
            position: [self.between(-30.0, 30.0), self.between(-30.0, 30.0), self.between(-20.0, 0.0)],
            yaw: self.between(-10.0, 10.0),
        }
    }
}

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn distance(start: Pose, finish: Pose) -> f64 {
    length(std::array::from_fn(|axis| finish.position[axis] - start.position[axis]))
}

/// It starts exactly at `start` and ends exactly at `finish`, its yaw turned the short way.
fn ends_where_told(start: Pose, finish: Pose, first: Trajectory, last: Trajectory) {
    assert_eq!((first.position, first.yaw), (start.position, start.yaw));
    assert_eq!((last.position, last.yaw), (finish.position, nearest_heading(start.yaw, finish.yaw).unwrap()));
    assert_eq!(first.time, 0.0);
}

/// It leaves `start` moving as `start` was, through acceleration.
fn leaves_as_it_was_moving(start: Trajectory, first: Trajectory) {
    let close = |actual: f64, expected: f64| (actual - expected).abs() <= 1e-12 * (1.0 + expected.abs());
    for axis in 0..3 {
        assert!(close(first.velocity[axis], start.velocity[axis]), "{first:?} left {start:?}");
        assert!(close(first.acceleration[axis], start.acceleration[axis]), "{first:?} left {start:?}");
    }
    assert!(close(first.yaw_rate, start.yaw_rate) && close(first.yaw_acceleration, start.yaw_acceleration));
}

fn ends_at_rest(last: Trajectory) {
    let rest = Trajectory { position: last.position, yaw: last.yaw, ..Trajectory::default() };
    assert_eq!(last, rest);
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

/// Sampled finely, it never goes faster or accelerates harder than its limits, and nothing it
/// reports jumps between neighbouring samples by more than its rate allows.
fn keeps_limits(duration: f64, sample: impl Fn(f64) -> Trajectory, max_speed: f64, max_acceleration: f64) {
    const STEPS: u32 = 2000;
    // Rounding must not take the last past the end, where a linear leg cannot be sampled.
    let samples: Vec<Trajectory> =
        (0..=STEPS).map(|step| sample((duration * f64::from(step) / f64::from(STEPS)).min(duration))).collect();
    for sample in &samples {
        assert!(length(sample.velocity) <= max_speed * (1.0 + 1e-12), "{sample:?}");
        assert!(length(sample.acceleration) <= max_acceleration * (1.0 + 1e-12), "{sample:?}");
    }
    let fastest_turn = samples.iter().map(|sample| sample.yaw_rate.abs()).fold(0.0, f64::max);
    for pair in samples.windows(2) {
        let (now, next) = (pair[0], pair[1]);
        let moved = length(std::array::from_fn(|axis| next.position[axis] - now.position[axis]));
        let interval = duration / f64::from(STEPS);
        assert!(moved <= max_speed * interval * (1.0 + 1e-9) + 1e-12, "jumped {moved} m in {interval} s");
        assert!(
            (next.yaw - now.yaw).abs() <= fastest_turn * interval * 1.01 + 1e-12,
            "yaw jumped from {now:?} to {next:?}"
        );
    }
}

#[test]
fn quintic_legs() {
    let mut random = Random(1);
    for _ in 0..LEGS {
        let (start, finish) = (random.pose(), random.pose());
        let (max_speed, max_acceleration) = (random.between(0.5, 5.0), random.between(0.5, 5.0));
        let leg = QuinticLeg::new(start, finish, max_speed, max_acceleration).unwrap();
        let sample = |time: f64| leg.sample(time).unwrap();
        let last = sample(leg.duration());
        ends_where_told(start, finish, sample(0.0), last);
        ends_at_rest(last);
        assert_eq!(sample(0.0).velocity, [0.0; 3]);
        rates_are_derivatives(leg.duration(), sample, &[], false);
        keeps_limits(leg.duration(), sample, max_speed, max_acceleration);
    }
}

#[test]
fn linear_legs() {
    let mut random = Random(2);
    for number in 0..LEGS {
        let (start, finish) = (random.pose(), random.pose());
        // Now and then at rest at one end, never at both.
        let (mut start_speed, mut finish_speed) = (random.between(0.0, 5.0), random.between(0.0, 5.0));
        match number % 3 {
            0 => start_speed = 0.0,
            1 => finish_speed = 0.0,
            _ => {}
        }
        let leg = LinearLeg::new(start, finish, start_speed, finish_speed).unwrap();
        let sample = |time: f64| leg.sample(time).unwrap();
        let (first, last) = (sample(0.0), sample(leg.duration()));
        ends_where_told(start, finish, first, last);
        assert!((length(first.velocity) - start_speed).abs() < 1e-12, "{first:?}");
        assert!((length(last.velocity) - finish_speed).abs() < 1e-12, "{last:?}");
        rates_are_derivatives(leg.duration(), sample, &[], false);
        // At constant acceleration a over a length L, v₁² = v₀² + 2aL.
        let acceleration = (finish_speed.powi(2) - start_speed.powi(2)).abs() / (2.0 * distance(start, finish));
        keeps_limits(leg.duration(), sample, start_speed.max(finish_speed), acceleration);
    }
}

#[test]
fn trapezoidal_legs() {
    let mut random = Random(3);
    let (mut short, mut long) = (0, 0);
    for _ in 0..LEGS {
        let (start, far) = (random.pose(), random.pose());
        // Short legs as well as long ones, so that some never reach their speed limit.
        let scale = random.between(0.02, 1.0);
        let position =
            std::array::from_fn(|axis| start.position[axis] + scale * (far.position[axis] - start.position[axis]));
        let finish = Pose { position, ..far };
        let (max_speed, max_acceleration) = (random.between(0.5, 5.0), random.between(0.5, 5.0));
        let leg = TrapezoidalLeg::new(start, finish, max_speed, max_acceleration).unwrap();
        // It peaks at its speed limit, or halfway if it gets there first, where v² = aL. Speeding
        // up and slowing down each take `ramp` and between them cover peak × ramp; it cruises
        // the rest at its peak.
        let line = distance(start, finish);
        let peak = max_speed.min((max_acceleration * line).sqrt());
        let ramp = peak / max_acceleration;
        let duration = 2.0 * ramp + (line - peak * ramp) / peak;
        assert!((leg.duration() - duration).abs() <= 1e-9 * duration, "{} s, not {duration} s", leg.duration());
        if peak < max_speed {
            short += 1;
        } else {
            long += 1;
        }
        let sample = |time: f64| leg.sample(time).unwrap();
        let last = sample(leg.duration());
        ends_where_told(start, finish, sample(0.0), last);
        ends_at_rest(last);
        assert_eq!(sample(0.0).velocity, [0.0; 3]);
        rates_are_derivatives(leg.duration(), sample, &[ramp, duration - ramp], false);
        keeps_limits(leg.duration(), sample, max_speed, max_acceleration);
    }
    assert!(short > 30 && long > 30, "{short} short legs and {long} long ones");
}

#[test]
fn quintic_transitions() {
    let mut random = Random(4);
    let mut accelerating_found = 0;
    for number in 0..LEGS {
        let (from, finish) = (random.pose(), random.pose());
        let (max_speed, max_acceleration) = (random.between(0.5, 5.0), random.between(0.5, 5.0));
        // Mostly moving with no acceleration, as from a measured velocity. One in three also
        // accelerates, and then a longer duration can mean a faster start, so that there may be
        // no duration that keeps the limits.
        let accelerating = number % 3 == 0;
        let start = Trajectory {
            position: from.position,
            velocity: random.vector(0.8 * max_speed),
            acceleration: if accelerating { random.vector(0.3 * max_acceleration) } else { [0.0; 3] },
            yaw: from.yaw,
            yaw_rate: random.between(-0.5, 0.5),
            yaw_acceleration: if accelerating { random.between(-0.2, 0.2) } else { 0.0 },
            ..Trajectory::default()
        };
        let leg = match QuinticTransition::new(start, finish, max_speed, max_acceleration) {
            Ok(leg) => leg,
            Err(Error::NoDuration) if accelerating => continue,
            Err(error) => panic!("{error}: from {start:?} to {finish:?}"),
        };
        accelerating_found += usize::from(accelerating);
        let sample = |time: f64| leg.sample(time).unwrap();
        let (first, last) = (sample(0.0), sample(leg.duration()));
        ends_where_told(from, finish, first, last);
        leaves_as_it_was_moving(start, first);
        ends_at_rest(last);
        rates_are_derivatives(leg.duration(), sample, &[], false);
        keeps_limits(leg.duration(), sample, max_speed, max_acceleration);
    }
    assert!(accelerating_found > 10, "{accelerating_found} accelerating starts found a duration");
}

#[test]
fn spline_legs() {
    let mut random = Random(5);
    let mut accelerating_found = 0;
    for number in 0..LEGS {
        let (from, finish) = (random.pose(), random.pose());
        let (max_speed, max_acceleration) = (random.between(0.5, 5.0), random.between(0.5, 5.0));
        let limits = SplineLimits {
            max_jerk: random.between(0.5, 20.0),
            max_snap: random.between(0.5, 100.0),
            max_yaw_rate: random.between(0.2, 2.0),
            max_yaw_acceleration: random.between(0.2, 2.0),
        };
        // A third start at rest, a third moving, and a third from anywhere along another spline,
        // accelerating through snap as it was. From such a start, as for a transition, a longer
        // duration can mean a faster start, so that there may be no duration that keeps the limits.
        let (moving, accelerating) = (number % 3 != 0, number % 3 == 2);
        let mut start = Trajectory { position: from.position, yaw: from.yaw, ..Trajectory::default() };
        if moving {
            start.velocity = random.vector(0.8 * max_speed);
            start.yaw_rate = random.between(-0.5, 0.5) * limits.max_yaw_rate;
        }
        if accelerating {
            let before = SplineLeg::new(start, random.pose(), max_speed, max_acceleration, limits).unwrap();
            start = before.sample(random.between(0.05, 0.95) * before.duration()).unwrap();
        }
        let from = Pose { position: start.position, yaw: start.yaw };
        let leg = match SplineLeg::new(start, finish, max_speed, max_acceleration, limits) {
            Ok(leg) => leg,
            Err(Error::NoDuration) if accelerating => continue,
            Err(error) => panic!("{error}: from {start:?} to {finish:?} within {limits:?}"),
        };
        accelerating_found += usize::from(accelerating);
        let sample = |time: f64| leg.sample(time).unwrap();
        let (first, last) = (sample(0.0), sample(leg.duration()));
        ends_where_told(from, finish, first, last);
        leaves_as_it_was_moving(start, first);
        for axis in 0..3 {
            assert!((first.jerk[axis] - start.jerk[axis]).abs() <= 1e-12 * (1.0 + start.jerk[axis].abs()));
            assert!((first.snap[axis] - start.snap[axis]).abs() <= 1e-12 * (1.0 + start.snap[axis].abs()));
        }
        ends_at_rest(last);
        rates_are_derivatives(leg.duration(), sample, &[], true);
        keeps_limits(leg.duration(), sample, max_speed, max_acceleration);
        for step in 0..=2000 {
            let at = sample(leg.duration() * f64::from(step) / 2000.0);
            assert!(length(at.jerk) <= limits.max_jerk * (1.0 + 1e-12), "{at:?}");
            assert!(length(at.snap) <= limits.max_snap * (1.0 + 1e-12), "{at:?}");
            assert!(at.yaw_rate.abs() <= limits.max_yaw_rate * (1.0 + 1e-12), "{at:?}");
            assert!(at.yaw_acceleration.abs() <= limits.max_yaw_acceleration * (1.0 + 1e-12), "{at:?}");
        }
    }
    assert!(accelerating_found > 50, "{accelerating_found} of 100 accelerating starts found a duration");
}
