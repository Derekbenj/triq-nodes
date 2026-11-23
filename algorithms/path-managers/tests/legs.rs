//! Every kind of leg, over many pseudo-random ones: it starts and ends where it was told, each
//! of its rates is the derivative of what it is the rate of, and it keeps its limits.
use triq_algorithm_path_managers::{Pose, QuinticLeg, nearest_heading};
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

/// It starts exactly at `start` and ends exactly at `finish`, its yaw turned the short way.
fn ends_where_told(start: Pose, finish: Pose, first: Trajectory, last: Trajectory) {
    assert_eq!((first.position, first.yaw), (start.position, start.yaw));
    assert_eq!((last.position, last.yaw), (finish.position, nearest_heading(start.yaw, finish.yaw)));
    assert_eq!(first.time, 0.0);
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
    let samples: Vec<Trajectory> =
        (0..=STEPS).map(|step| sample(duration * f64::from(step) / f64::from(STEPS))).collect();
    let fastest_turn = samples.iter().map(|sample| sample.yaw_rate.abs()).fold(0.0, f64::max);
    for pair in samples.windows(2) {
        let (now, next) = (pair[0], pair[1]);
        assert!(length(now.velocity) <= max_speed * (1.0 + 1e-12), "{now:?}");
        assert!(length(now.acceleration) <= max_acceleration * (1.0 + 1e-12), "{now:?}");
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
