//! Rest to rest through snap: the degree-9 smoothstep along a line and round a turn, admitted only
//! when its whole curve keeps its limits and passes its admission test.
use std::f64::consts::TAU;
use triq_algorithm_path_managers::{Error, Limits, MotionBounds, Pose, SplineLeg, SplineLimits};
use triq_message_types::Trajectory;

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!((actual - expected).abs() <= tolerance, "{actual} is not {expected}");
}

fn at(position: [f64; 3], yaw: f64) -> Pose {
    Pose { position, yaw }
}

fn limits() -> Limits {
    Limits { max_speed: 2.0, max_acceleration: 1.5, max_yaw_rate: 0.3, max_yaw_acceleration: 0.5 }
}

/// The `order`th derivative with u = t/T, at `u`, of S = 126u⁵ - 420u⁶ + 540u⁷ - 315u⁸ + 70u⁹.
/// From rest to rest with its first four derivatives zero at both ends, the rate of a degree-9
/// polynomial is k u⁴(1 - u)⁴, and S(1) = 1 makes k = 1/B(5, 5) = 630. These are 630(u⁴ - 4u⁵ +
/// 6u⁶ - 4u⁷ + u⁸) integrated.
fn smoothstep(u: f64, order: usize) -> f64 {
    let powers = [0.0, 0.0, 0.0, 0.0, 0.0, 126.0, -420.0, 540.0, -315.0, 70.0];
    let falling = |power: usize| (0..order).map(|k| (power - k) as f64).product::<f64>();
    (order..10).map(|power| powers[power] * falling(power) * u.powi((power - order) as i32)).sum()
}

/// How many times the duration was grown by a quarter from `estimate`, which must be a whole number.
fn growths(duration: f64, estimate: f64) -> f64 {
    let growths = (duration / estimate).ln() / 1.25f64.ln();
    assert!((growths - growths.round()).abs() < 1e-9 && growths.round() >= 0.0, "{duration} s from {estimate} s");
    growths.round()
}

/// The largest of each rate over 10 001 samples: speed, acceleration, jerk, snap, yaw rate and
/// yaw acceleration.
fn sampled(leg: &SplineLeg) -> [f64; 6] {
    let mut most = [0.0f64; 6];
    for step in 0..=10_000 {
        let s = leg.sample(leg.duration() * f64::from(step) / 10_000.0).unwrap();
        let rates = [
            length(s.velocity),
            length(s.acceleration),
            length(s.jerk),
            length(s.snap),
            s.yaw_rate.abs(),
            s.yaw_acceleration.abs(),
        ];
        for (most, rate) in most.iter_mut().zip(rates) {
            *most = most.max(rate);
        }
    }
    most
}

fn as_array(bounds: MotionBounds) -> [f64; 6] {
    [bounds.speed, bounds.acceleration, bounds.jerk, bounds.snap, bounds.yaw_rate, bounds.yaw_acceleration]
}

fn limits_array(limits: Limits, spline: SplineLimits) -> [f64; 6] {
    [
        limits.max_speed,
        limits.max_acceleration,
        spline.max_jerk,
        spline.max_snap,
        limits.max_yaw_rate,
        limits.max_yaw_acceleration,
    ]
}

#[test]
fn it_is_the_degree_9_smoothstep_along_its_line_and_round_its_turn_through_snap() {
    let (start, finish) = (at([-1.0, 4.0, -3.0], -0.3), at([5.0, -4.0, -3.0], 0.5));
    let leg = SplineLeg::new(start, finish, limits(), SplineLimits::default()).unwrap();
    let duration = leg.duration();
    for tenth in 1..10 {
        let u = f64::from(tenth) / 10.0;
        let sample = leg.sample(u * duration).unwrap();
        let vectors = [sample.position, sample.velocity, sample.acceleration, sample.jerk, sample.snap];
        for (order, vector) in vectors.into_iter().enumerate() {
            for (axis, value) in vector.into_iter().enumerate() {
                let line = finish.position[axis] - start.position[axis];
                let from = if order == 0 { start.position[axis] } else { 0.0 };
                let expected = from + line * smoothstep(u, order) / duration.powi(order as i32);
                close(value, expected, 1e-9 * (1.0 + expected.abs()));
            }
        }
        close(sample.yaw, -0.3 + 0.8 * smoothstep(u, 0), 1e-12);
        close(sample.yaw_rate, 0.8 * smoothstep(u, 1) / duration, 1e-12);
        close(sample.yaw_acceleration, 0.8 * smoothstep(u, 2) / duration.powi(2), 1e-12);
    }
    assert_eq!(leg.finish(), finish);
}

/// Where the smoothstep's rates peak, as fractions u of the way through: S' and S''' halfway, S''
/// where x = 1 - 2u is 1/√7, and S'''' where x² = (30 - √480)/70, the smaller root of
/// 35x⁴ - 30x² + 3 = 0.
fn peak_points() -> [f64; 3] {
    let x = ((30.0 - 480f64.sqrt()) / 70.0).sqrt();
    [0.5, (1.0 - 1.0 / 7f64.sqrt()) / 2.0, (1.0 - x) / 2.0]
}

/// Each rate where it peaks: speed, acceleration, jerk, snap, yaw rate and yaw acceleration.
fn peaks(leg: &SplineLeg) -> [f64; 6] {
    let [half, accelerating, snapping] = peak_points().map(|u| leg.sample(u * leg.duration()).unwrap());
    [
        length(half.velocity),
        length(accelerating.acceleration),
        length(half.jerk),
        length(snapping.snap),
        half.yaw_rate.abs(),
        accelerating.yaw_acceleration.abs(),
    ]
}

#[test]
fn its_duration_is_exactly_what_its_tightest_limit_needs() {
    // The smoothstep's rates peak at S' = 315/128 and S''' = 315/4 halfway; S'' = (315/8) x(1 - x²)³
    // and S'''' = (315/2) x(1 - x²)(42x² - 18), with x = 1 - 2u, peak at x² = 1/7 and where
    // 35x⁴ - 30x² + 3 = 0. A rate of order k over a way w, against a limit l, needs
    // T = (S⁽ᵏ⁾ w / l)^(1/k): each case below makes a different one the longest, and that rate
    // reaches its limit exactly where it peaks.
    let s2 = 315.0 / 8.0 * 216.0 / 343.0 / 7f64.sqrt();
    let x2 = (30.0 - 480f64.sqrt()) / 70.0;
    let s4 = 315.0 / 2.0 * x2.sqrt() * (1.0 - x2) * (18.0 - 42.0 * x2);
    let free = SplineLimits::default();
    let cases = [
        // 10 m at 2 m/s: 315/128 × 10 / 2 = 12.3 s, longer than the others.
        (at([6.0, 8.0, 0.0], 0.0), limits(), free, 315.0 / 128.0 * 10.0 / 2.0, 0),
        // At 0.1 m/s²: √(S'' × 10 / 0.1) = 30.6 s.
        (at([6.0, 8.0, 0.0], 0.0), Limits { max_acceleration: 0.1, ..limits() }, free, (s2 * 10.0 / 0.1).sqrt(), 1),
        // At a jerk of 0.01 m/s³: ∛(315/4 × 10 / 0.01) = 42.8 s.
        (
            at([6.0, 8.0, 0.0], 0.0),
            limits(),
            SplineLimits { max_jerk: 0.01, ..free },
            (78.75 * 10.0 / 0.01f64).cbrt(),
            2,
        ),
        // At a snap of 1e-4 m/s⁴: ∜(S'''' × 10 / 1e-4) = 88.8 s.
        (at([6.0, 8.0, 0.0], 0.0), limits(), SplineLimits { max_snap: 1e-4, ..free }, (s4 * 10.0 / 1e-4).powf(0.25), 3),
        // A turn of 3 rad where it stands at 0.3 rad/s: 315/128 × 3 / 0.3 = 24.6 s.
        (at([0.0; 3], 3.0), limits(), free, 315.0 / 128.0 * 3.0 / 0.3, 4),
        // At 0.01 rad/s²: √(S'' × 3 / 0.01) = 53.0 s.
        (at([0.0; 3], 3.0), Limits { max_yaw_acceleration: 0.01, ..limits() }, free, (s2 * 3.0 / 0.01).sqrt(), 5),
    ];
    for (finish, limits, spline, duration, binding) in cases {
        let leg = SplineLeg::new(Pose::default(), finish, limits, spline).unwrap();
        close(leg.duration(), duration, 1e-12 * duration);
        let allowed = limits_array(limits, spline);
        close(peaks(&leg)[binding] / allowed[binding], 1.0, 1e-9);
        for (most, allowed) in sampled(&leg).into_iter().zip(allowed) {
            assert!(most <= allowed * (1.0 + 1e-12), "{most} over {allowed}");
        }
    }
}

#[test]
fn its_bounds_are_its_peaks_exactly() {
    // The first leg's turn decides its time, so its speed is well inside its limit, and the
    // second's line does, so its yaw rate is: a bound that said its limit would be far from its peak.
    for finish in [at([4.0, 1.0, -2.0], 1.2), at([8.0, 6.0, -2.0], 0.2)] {
        let leg = SplineLeg::new(Pose::default(), finish, limits(), SplineLimits::default()).unwrap();
        let (bounds, peaks, most) = (as_array(leg.bounds()), peaks(&leg), sampled(&leg));
        for ((bound, peak), most) in bounds.into_iter().zip(peaks).zip(most) {
            close(bound, peak, 1e-12 * peak);
            assert!(most <= bound * (1.0 + 1e-12), "{most} past {bound}");
        }
    }
}

#[test]
fn each_limit_alone_can_be_what_makes_the_leg_longer_and_it_keeps_each() {
    let free = SplineLimits::default();
    let finish = at([4.0, 2.0, -2.0], 0.7);
    let unhurried = SplineLeg::new(Pose::default(), finish, limits(), free).unwrap().duration();
    for (limits, spline) in [
        (limits(), SplineLimits { max_jerk: 0.05, ..free }),
        (limits(), SplineLimits { max_snap: 0.05, ..free }),
        (Limits { max_yaw_rate: 0.05, ..limits() }, free),
        (Limits { max_yaw_acceleration: 0.01, ..limits() }, free),
    ] {
        let leg = SplineLeg::new(Pose::default(), finish, limits, spline).unwrap();
        assert!(leg.duration() > unhurried, "{limits:?} {spline:?}");
        for (most, allowed) in sampled(&leg).into_iter().zip(limits_array(limits, spline)) {
            assert!(most <= allowed * (1.0 + 1e-12), "{most} over {allowed}");
        }
    }
}

#[test]
fn its_yaw_never_turns_back() {
    let leg = SplineLeg::new(at([1.0; 3], 2.0), at([3.0, -1.0, 0.0], -2.5), limits(), SplineLimits::default()).unwrap();
    let mut previous = 2.0;
    for step in 0..=2000 {
        let sample = leg.sample(leg.duration() * f64::from(step) / 2000.0).unwrap();
        assert!(sample.yaw >= previous && sample.yaw_rate >= 0.0, "{sample:?}");
        previous = sample.yaw;
    }
    close(previous, 2.0 + (TAU - 4.5), 1e-12);
}

#[test]
fn its_rates_are_the_derivatives_of_where_it_is_through_snap() {
    let leg = SplineLeg::new(at([1.0, -2.0, -3.0], 0.2), at([4.0, 2.0, -2.0], 0.7), limits(), SplineLimits::default());
    let leg = leg.unwrap();
    let step = leg.duration() * 1e-6;
    for tenth in 1..10 {
        let time = leg.duration() * f64::from(tenth) / 10.0;
        let (before, now, after) =
            (leg.sample(time - step).unwrap(), leg.sample(time).unwrap(), leg.sample(time + step).unwrap());
        let rate = |before: f64, after: f64| (after - before) / (2.0 * step);
        for axis in 0..3 {
            for (before, after, reported) in [
                (before.position, after.position, now.velocity),
                (before.velocity, after.velocity, now.acceleration),
                (before.acceleration, after.acceleration, now.jerk),
                (before.jerk, after.jerk, now.snap),
            ] {
                close(rate(before[axis], after[axis]), reported[axis], 1e-7);
            }
        }
        close(rate(before.yaw, after.yaw), now.yaw_rate, 1e-7);
        close(rate(before.yaw_rate, after.yaw_rate), now.yaw_acceleration, 1e-7);
    }
}

#[test]
fn it_starts_and_ends_at_rest_through_snap_exactly_where_it_was_told() {
    let (start, finish) = (at([1.0, -2.0, -3.0], 0.2), at([4.0, 2.0, -2.0], 0.7));
    let leg = SplineLeg::new(start, finish, limits(), SplineLimits::default()).unwrap();
    assert_eq!(
        leg.sample(0.0).unwrap(),
        Trajectory { position: start.position, yaw: start.yaw, ..Trajectory::default() }
    );
    let rest = Trajectory { position: finish.position, yaw: finish.yaw, ..Trajectory::default() };
    assert_eq!(leg.sample(leg.duration()).unwrap(), rest);
    assert_eq!(leg.sample(leg.duration() + 1.0).unwrap(), rest);
    // The curve itself: a millionth of the leg before its end, its snap is about five
    // millionths of its last control point, and the rest smaller by a millionth each.
    let last = leg.sample(leg.duration() * (1.0 - 1e-6)).unwrap();
    assert!(length(std::array::from_fn(|axis| last.position[axis] - rest.position[axis])) < 1e-12);
    assert!(length(last.velocity) < 1e-12 && length(last.acceleration) < 1e-12, "{last:?}");
    assert!(length(last.jerk) < 1e-9 && length(last.snap) < 1e-3, "{last:?}");
}

#[test]
fn a_turn_where_it_stands_is_timed_by_its_yaw_limits_and_stays_put() {
    // A turn of 1 rad at no more than 0.3 rad/s takes at least 1 / 0.3 s.
    let here = at([1.0, 2.0, -3.0], 0.0);
    let leg = SplineLeg::new(here, at(here.position, 1.0), limits(), SplineLimits::default()).unwrap();
    assert!(leg.duration() >= 1.0 / 0.3, "{} s", leg.duration());
    let middle = leg.sample(leg.duration() / 2.0).unwrap();
    assert_eq!((middle.position, middle.velocity), (here.position, [0.0; 3]));
    close(middle.yaw, 0.5, 1e-12);
}

#[test]
fn from_2_9_to_minus_2_9_it_turns_the_short_way_and_never_jumps() {
    for side in [1.0, -1.0] {
        let leg = SplineLeg::new(
            at([0.0; 3], side * 2.9),
            at([7.0, 2.0, -3.0], -side * 2.9),
            limits(),
            SplineLimits::default(),
        );
        let leg = leg.unwrap();
        close(leg.sample(leg.duration()).unwrap().yaw, side * (TAU - 2.9), 1e-12);
        let mut previous = side * 2.9;
        for step in 0..=1000 {
            let sample = leg.sample(leg.duration() * f64::from(step) / 1000.0).unwrap();
            assert!(side * (sample.yaw - previous) >= 0.0 && (sample.yaw - previous).abs() < 0.01, "{sample:?}");
            previous = sample.yaw;
        }
    }
}

#[test]
fn an_admission_test_lengthens_the_leg_until_it_passes() {
    let free = SplineLimits::default();
    let finish = at([4.0, 2.0, -2.0], 0.7);
    let quick = SplineLeg::new(Pose::default(), finish, limits(), free).unwrap();
    let mut asked = Vec::new();
    let gentle = SplineLeg::with_admission(Pose::default(), finish, limits(), free, |bounds| {
        asked.push(bounds);
        bounds.jerk <= 0.05
    })
    .unwrap();
    // Each duration it is asked about is a quarter longer than the last.
    assert!(growths(gentle.duration(), quick.duration()) >= 1.0);
    assert!(asked.len() > 1);
    assert_eq!(asked.last(), Some(&gentle.bounds()));
    for step in 0..=1000 {
        let sample = gentle.sample(gentle.duration() * f64::from(step) / 1000.0).unwrap();
        assert!(length(sample.jerk) <= 0.05, "{sample:?}");
    }
}

#[test]
fn an_admission_test_that_passes_nothing_leaves_no_leg_after_a_bounded_search() {
    let mut asked = 0;
    let refused = SplineLeg::with_admission(
        Pose::default(),
        at([4.0, 2.0, -2.0], 0.7),
        limits(),
        SplineLimits::default(),
        |_| {
            asked += 1;
            false
        },
    );
    assert_eq!(refused.unwrap_err(), Error::NoDuration);
    assert!((1..=64).contains(&asked), "asked {asked} times");
}

#[test]
fn with_nowhere_to_go_it_stands_still_but_that_too_must_be_admitted() {
    let here = at([1.0, 2.0, -3.0], 2.9);
    let finish = at(here.position, 2.9 + TAU);
    let leg = SplineLeg::new(here, finish, limits(), SplineLimits::default()).unwrap();
    assert_eq!(leg.duration(), 0.0);
    assert_eq!(leg.bounds(), MotionBounds::default());
    assert_eq!(leg.sample(0.0).unwrap(), Trajectory { position: here.position, yaw: 2.9, ..Trajectory::default() });
    let refused = SplineLeg::with_admission(here, finish, limits(), SplineLimits::default(), |_| false);
    assert_eq!(refused.unwrap_err(), Error::NoDuration);
}

#[test]
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let new = |limits: Limits, spline: SplineLimits| {
        SplineLeg::new(Pose::default(), at([4.0, 2.0, -2.0], 0.7), limits, spline)
    };
    let spline = SplineLimits::default();
    assert_eq!(
        new(limits(), SplineLimits { max_jerk: 0.0, ..spline }).unwrap_err(),
        Error::Limit { name: "max_jerk", value: 0.0 }
    );
    let nan = new(limits(), SplineLimits { max_snap: f64::NAN, ..spline }).unwrap_err();
    assert!(matches!(nan, Error::Limit { name: "max_snap", value } if value.is_nan()), "{nan:?}");
    let negative = new(Limits { max_yaw_rate: -0.1, ..limits() }, spline).unwrap_err();
    assert_eq!(negative, Error::Limit { name: "max_yaw_rate", value: -0.1 });
    assert_eq!(
        new(Limits { max_speed: 0.0, ..limits() }, spline).unwrap_err(),
        Error::Limit { name: "max_speed", value: 0.0 }
    );
    let leg = new(limits(), spline).unwrap();
    assert_eq!(leg.sample(-1.0).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(f64::NAN).unwrap_err(), Error::NotFinite);
}

#[test]
fn its_limits_are_settings_that_refuse_what_they_do_not_know_and_say_what_is_wrong() {
    let limits: SplineLimits = serde_json::from_str(r#"{"max_jerk": 5}"#).unwrap();
    assert_eq!(limits, SplineLimits { max_jerk: 5.0, ..SplineLimits::default() });
    assert!(serde_json::from_str::<SplineLimits>(r#"{"max_jrek": 5}"#).is_err());
    assert!(serde_json::from_str::<SplineLimits>(r#"{"max_yaw_rate": 0.3}"#).is_err());
    assert_eq!(SplineLimits::default().check(), Ok(()));
    let problem = SplineLimits { max_snap: 0.0, ..SplineLimits::default() }.check().unwrap_err();
    assert_eq!(problem.to_string(), "max_snap is 0: it must be a number more than zero");
    let problem = SplineLimits { max_jerk: -2.5, ..SplineLimits::default() }.check().unwrap_err();
    assert_eq!(problem.to_string(), "max_jerk is -2.5: it must be a number more than zero");
}
