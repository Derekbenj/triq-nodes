//! From a moving start, through snap, to rest at a place: a degree-9 polynomial in Bernstein
//! form, admitted only when its whole curve keeps its limits and passes its admission test.
use std::f64::consts::TAU;
use triq_algorithm_path_managers::{Error, MotionBounds, Pose, SplineLeg, SplineLimits};
use triq_message_types::Trajectory;

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!((actual - expected).abs() <= tolerance, "{actual} is not {expected}");
}

fn still(position: [f64; 3], yaw: f64) -> Trajectory {
    Trajectory { position, yaw, ..Trajectory::default() }
}

fn moving() -> Trajectory {
    Trajectory {
        position: [1.0, -2.0, -3.0],
        velocity: [0.5, 0.2, -0.1],
        acceleration: [0.1, 0.05, 0.0],
        jerk: [0.02, -0.01, 0.01],
        snap: [-0.01, 0.02, 0.0],
        yaw: 0.2,
        yaw_rate: 0.05,
        yaw_acceleration: -0.02,
        ..Trajectory::default()
    }
}

fn target() -> Pose {
    Pose { position: [4.0, 2.0, -2.0], yaw: 0.7 }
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

/// Sampled finely, every rate it has is within `limits`, as is everything `bounds` says.
fn keeps_all_limits(leg: &SplineLeg, max_speed: f64, max_acceleration: f64, limits: SplineLimits) {
    let bounds = leg.bounds();
    let within = |value: f64, bound: f64, limit: f64| value <= bound * (1.0 + 1e-12) && bound <= limit;
    for step in 0..=10_000 {
        let sample = leg.sample(leg.duration() * f64::from(step) / 10_000.0).unwrap();
        assert!(within(length(sample.velocity), bounds.speed, max_speed), "{sample:?} {bounds:?}");
        assert!(within(length(sample.acceleration), bounds.acceleration, max_acceleration), "{sample:?}");
        assert!(within(length(sample.jerk), bounds.jerk, limits.max_jerk), "{sample:?}");
        assert!(within(length(sample.snap), bounds.snap, limits.max_snap), "{sample:?}");
        assert!(within(sample.yaw_rate.abs(), bounds.yaw_rate, limits.max_yaw_rate), "{sample:?}");
        assert!(within(sample.yaw_acceleration.abs(), bounds.yaw_acceleration, limits.max_yaw_acceleration));
    }
}

#[test]
fn from_rest_to_rest_it_is_the_degree_9_smoothstep_through_snap() {
    let (start, finish) = (still([-1.0, 4.0, -3.0], -0.3), Pose { position: [5.0, -4.0, -3.0], yaw: 0.5 });
    let leg = SplineLeg::new(start, finish, 2.0, 1.5, SplineLimits::default()).unwrap();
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
}

#[test]
fn its_duration_is_its_estimate_grown_by_quarters_and_the_first_that_keeps_its_limits() {
    // 10 m at 2 m/s: a quintic leg would take 1.875 × 10 / 2 = 9.375 s, longer than the turn of
    // 0.8 rad needs at 0.3 rad/s. The smoothstep's rate peaks halfway at 630/2⁸ = 2.46, so its
    // speed is 24.6 m / T: over 9.375 s and 9.375 × 1.25 s it is past 2 m/s, and so the duration
    // is 9.375 s grown by a quarter at least twice.
    let (start, finish) = (still([-1.0, 4.0, -3.0], -0.3), Pose { position: [5.0, -4.0, -3.0], yaw: 0.5 });
    let leg = SplineLeg::new(start, finish, 2.0, 1.5, SplineLimits::default()).unwrap();
    let growths = (leg.duration() / 9.375).ln() / 1.25f64.ln();
    assert!((growths - growths.round()).abs() < 1e-9 && growths.round() >= 2.0, "{} s", leg.duration());
    keeps_all_limits(&leg, 2.0, 1.5, SplineLimits::default());
}

#[test]
fn its_duration_grows_from_the_longest_time_any_one_limit_needs() {
    // Each start and limits below make one term of the estimate the longest. 3 m/s and 2 m/s²
    // throughout, and no distance, so a quintic leg's time is zero.
    let here = still([0.0; 3], 0.0);
    let turned = Pose { yaw: 1.0, ..Pose::default() };
    let free = SplineLimits::default();
    let cases = [
        // A turn of 1 rad at 0.3 rad/s takes 3.33 s, and at 0.5 rad/s² √(1 / 0.5) = 1.41 s.
        (here, turned, free, 1.0 / 0.3),
        // At 2 rad/s it takes 0.5 s, and at 0.1 rad/s² √(1 / 0.1) = 3.16 s.
        (here, turned, SplineLimits { max_yaw_rate: 2.0, max_yaw_acceleration: 0.1, ..free }, 10f64.sqrt()),
        // Stopping from 1.5 m/s at 2 m/s² takes 0.75 s.
        (Trajectory { velocity: [1.5, 0.0, 0.0], ..here }, Pose::default(), free, 0.75),
        // Stopping a turn of 0.2 rad/s at 0.5 rad/s² takes 0.4 s.
        (Trajectory { yaw_rate: 0.2, ..here }, Pose::default(), free, 0.4),
        // Nothing to time it by but an acceleration: its limits' own time, 3 / 2 s.
        (Trajectory { acceleration: [0.5, 0.0, 0.0], ..here }, Pose::default(), free, 1.5),
    ];
    for (start, finish, limits, estimate) in cases {
        let leg = SplineLeg::new(start, finish, 3.0, 2.0, limits).unwrap();
        let growths = (leg.duration() / estimate).ln() / 1.25f64.ln();
        assert!(
            (growths - growths.round()).abs() < 1e-9 && growths.round() >= 0.0,
            "{} s from {estimate} s",
            leg.duration()
        );
    }
}

#[test]
fn it_leaves_its_start_as_it_was_moving_through_snap() {
    let start = moving();
    let leg = SplineLeg::new(start, target(), 3.0, 2.0, SplineLimits::default()).unwrap();
    let first = leg.sample(0.0).unwrap();
    assert_eq!((first.position, first.yaw), (start.position, start.yaw));
    let pairs = [
        (first.velocity, start.velocity),
        (first.acceleration, start.acceleration),
        (first.jerk, start.jerk),
        (first.snap, start.snap),
    ];
    for (actual, expected) in pairs {
        for axis in 0..3 {
            close(actual[axis], expected[axis], 1e-12);
        }
    }
    close(first.yaw_rate, start.yaw_rate, 1e-12);
    close(first.yaw_acceleration, start.yaw_acceleration, 1e-12);
}

#[test]
fn it_comes_to_rest_exactly_at_its_target_through_snap() {
    let leg = SplineLeg::new(moving(), target(), 3.0, 2.0, SplineLimits::default()).unwrap();
    let rest = still(target().position, target().yaw);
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
fn its_rates_are_the_derivatives_of_where_it_is_through_snap() {
    let leg = SplineLeg::new(moving(), target(), 3.0, 2.0, SplineLimits::default()).unwrap();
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
fn a_spline_from_the_middle_of_another_goes_on_as_smoothly_as_it_was_going() {
    // On to a place further along, past the first's target the way it was going.
    let first = SplineLeg::new(moving(), target(), 3.0, 2.0, SplineLimits::default()).unwrap();
    let midway = first.sample(0.4 * first.duration()).unwrap();
    let further = Pose { position: [7.0, 6.0, -1.0], yaw: 0.9 };
    let joined = SplineLeg::new(midway, further, 3.0, 2.0, SplineLimits::default()).unwrap().sample(0.0).unwrap();
    for (actual, expected) in [
        (joined.position, midway.position),
        (joined.velocity, midway.velocity),
        (joined.acceleration, midway.acceleration),
        (joined.jerk, midway.jerk),
        (joined.snap, midway.snap),
    ] {
        for axis in 0..3 {
            close(actual[axis], expected[axis], 1e-12);
        }
    }
    close(joined.yaw_rate, midway.yaw_rate, 1e-12);
}

#[test]
fn the_whole_leg_keeps_every_limit_and_its_bounds_say_no_less_than_it_reaches() {
    let tight = SplineLimits { max_jerk: 0.8, max_snap: 1.0, max_yaw_rate: 0.2, max_yaw_acceleration: 0.1 };
    for limits in [SplineLimits::default(), tight] {
        let leg = SplineLeg::new(moving(), target(), 3.0, 2.0, limits).unwrap();
        keeps_all_limits(&leg, 3.0, 2.0, limits);
    }
}

#[test]
fn each_limit_alone_can_be_what_makes_the_leg_longer_and_it_keeps_each() {
    let start = still([0.0; 3], 0.0);
    let free = SplineLimits::default();
    let unhurried = SplineLeg::new(start, target(), 3.0, 2.0, free).unwrap().duration();
    for limits in [
        SplineLimits { max_jerk: 0.05, ..free },
        SplineLimits { max_snap: 0.05, ..free },
        SplineLimits { max_yaw_rate: 0.05, ..free },
        SplineLimits { max_yaw_acceleration: 0.01, ..free },
    ] {
        let leg = SplineLeg::new(start, target(), 3.0, 2.0, limits).unwrap();
        assert!(leg.duration() > unhurried, "{limits:?}");
        keeps_all_limits(&leg, 3.0, 2.0, limits);
    }
}

#[test]
fn an_admission_test_lengthens_the_leg_until_it_passes() {
    let limits = SplineLimits::default();
    let quick = SplineLeg::new(still([0.0; 3], 0.0), target(), 3.0, 2.0, limits).unwrap();
    let mut asked = Vec::new();
    let gentle = SplineLeg::with_admission(still([0.0; 3], 0.0), target(), 3.0, 2.0, limits, |bounds| {
        asked.push(bounds);
        bounds.jerk <= 0.05
    })
    .unwrap();
    assert!(gentle.duration() > quick.duration());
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
    let refused = SplineLeg::with_admission(still([0.0; 3], 0.0), target(), 3.0, 2.0, SplineLimits::default(), |_| {
        asked += 1;
        false
    });
    assert_eq!(refused.unwrap_err(), Error::NoDuration);
    assert!((1..=64).contains(&asked), "asked {asked} times");
}

#[test]
fn with_nowhere_to_go_it_stands_still_but_that_too_must_be_admitted() {
    let here = still([1.0, 2.0, -3.0], 2.9);
    let finish = Pose { position: here.position, yaw: 2.9 + TAU };
    let leg = SplineLeg::new(here, finish, 3.0, 2.0, SplineLimits::default()).unwrap();
    assert_eq!(leg.duration(), 0.0);
    assert_eq!(leg.bounds(), MotionBounds::default());
    assert_eq!(leg.sample(0.0).unwrap(), here);
    let refused = SplineLeg::with_admission(here, finish, 3.0, 2.0, SplineLimits::default(), |_| false);
    assert_eq!(refused.unwrap_err(), Error::NoDuration);
}

#[test]
fn turning_where_it_stands_takes_as_long_as_its_yaw_limits_need() {
    // A turn of 1 rad at no more than 0.3 rad/s takes at least 1 / 0.3 s.
    let here = still([1.0, 2.0, -3.0], 0.0);
    let leg = SplineLeg::new(here, Pose { position: here.position, yaw: 1.0 }, 3.0, 2.0, SplineLimits::default());
    let leg = leg.unwrap();
    assert!(leg.duration() >= 1.0 / 0.3, "{} s", leg.duration());
    let middle = leg.sample(leg.duration() / 2.0).unwrap();
    assert_eq!(middle.position, here.position);
    close(middle.yaw, 0.5, 1e-12);
    keeps_all_limits(&leg, 3.0, 2.0, SplineLimits::default());
}

#[test]
fn from_2_9_to_minus_2_9_it_turns_the_short_way_and_never_jumps() {
    for side in [1.0, -1.0] {
        let start = Trajectory { velocity: [0.3, 0.2, 0.0], ..still([0.0; 3], side * 2.9) };
        let finish = Pose { position: [7.0, 2.0, -3.0], yaw: -side * 2.9 };
        let leg = SplineLeg::new(start, finish, 3.0, 2.0, SplineLimits::default()).unwrap();
        close(leg.sample(leg.duration()).unwrap().yaw, side * (TAU - 2.9), 1e-12);
        let mut previous = start.yaw;
        for step in 0..=1000 {
            let sample = leg.sample(leg.duration() * f64::from(step) / 1000.0).unwrap();
            assert!(side * (sample.yaw - previous) >= -1e-15 && (sample.yaw - previous).abs() < 0.01, "{sample:?}");
            previous = sample.yaw;
        }
    }
}

#[test]
fn a_start_that_must_break_a_limit_whatever_the_duration_finds_none() {
    // At its speed limit and speeding up: it is over the limit at once, however long it takes.
    let racing = Trajectory { velocity: [3.0, 0.0, 0.0], acceleration: [0.5, 0.0, 0.0], ..Trajectory::default() };
    assert_eq!(SplineLeg::new(racing, target(), 3.0, 2.0, SplineLimits::default()).unwrap_err(), Error::NoDuration);
}

#[test]
fn a_start_already_past_its_limits_is_refused() {
    let limits = SplineLimits::default();
    for start in [
        Trajectory { velocity: [3.01, 0.0, 0.0], ..Trajectory::default() },
        Trajectory { acceleration: [0.0, 2.01, 0.0], ..Trajectory::default() },
        Trajectory { jerk: [0.0, 0.0, 20.01], ..Trajectory::default() },
        Trajectory { snap: [100.01, 0.0, 0.0], ..Trajectory::default() },
        Trajectory { yaw_rate: -0.31, ..Trajectory::default() },
        Trajectory { yaw_acceleration: 0.51, ..Trajectory::default() },
    ] {
        assert_eq!(SplineLeg::new(start, target(), 3.0, 2.0, limits).unwrap_err(), Error::StartBeyondLimits);
    }
}

#[test]
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let new = |start: Trajectory, limits: SplineLimits| SplineLeg::new(start, target(), 3.0, 2.0, limits);
    let limits = SplineLimits::default();
    assert_eq!(new(moving(), SplineLimits { max_jerk: 0.0, ..limits }).unwrap_err(), Error::NotPositive);
    assert_eq!(new(moving(), SplineLimits { max_yaw_rate: -0.1, ..limits }).unwrap_err(), Error::NotPositive);
    assert_eq!(new(moving(), SplineLimits { max_snap: f64::NAN, ..limits }).unwrap_err(), Error::NotFinite);
    let bad = Trajectory { snap: [0.0, f64::INFINITY, 0.0], ..moving() };
    assert_eq!(new(bad, limits).unwrap_err(), Error::NotFinite);
    assert_eq!(SplineLeg::new(moving(), target(), 0.0, 2.0, limits).unwrap_err(), Error::NotPositive);
    let leg = new(moving(), limits).unwrap();
    assert_eq!(leg.sample(-1.0).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(f64::NAN).unwrap_err(), Error::NotFinite);
}

#[test]
fn its_limits_are_settings_that_say_what_is_wrong_with_them() {
    let limits: SplineLimits = serde_json::from_str(r#"{"max_jerk": 5}"#).unwrap();
    assert_eq!(limits, SplineLimits { max_jerk: 5.0, ..SplineLimits::default() });
    assert_eq!(SplineLimits::default().check(), Ok(()));
    let problem = SplineLimits { max_snap: 0.0, ..SplineLimits::default() }.check().unwrap_err();
    assert_eq!(problem, "max_snap is 0: it must be more than zero");
    let problem = SplineLimits { max_yaw_acceleration: -2.5, ..SplineLimits::default() }.check().unwrap_err();
    assert_eq!(problem, "max_yaw_acceleration is -2.5: it must be more than zero");
}
