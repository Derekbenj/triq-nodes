//! Rest to rest by ROScopter's quintic smoothstep `s = t³(10 - 15t + 6t²)`, against its closed form.
use std::f64::consts::TAU;
use triq_algorithm_path_managers::{Error, Pose, QuinticLeg};
use triq_message_types::Trajectory;

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-12, "{actual} is not {expected}");
}

fn at(position: [f64; 3], yaw: f64) -> Pose {
    Pose { position, yaw }
}

#[test]
fn a_long_leg_is_timed_by_its_speed_and_reaches_it_exactly_halfway() {
    // s' = 30t²(1 - t)² peaks halfway at 30/16 = 1.875, so 50 m at 2 m/s takes 1.875 × 50 / 2 =
    // 46.875 s. Its acceleration alone would allow √(10/√3 × 50 / 10) = 5.4 s.
    let leg = QuinticLeg::new(Pose::default(), at([30.0, 40.0, 0.0], 0.0), 2.0, 10.0).unwrap();
    close(leg.duration(), 46.875);
    let halfway = leg.sample(46.875 / 2.0).unwrap();
    close(length(halfway.velocity), 2.0);
    // Halfway in time is halfway in distance, and s'' = 60t(1 - t)(1 - 2t) is zero there.
    for (actual, expected) in halfway.position.into_iter().zip([15.0, 20.0, 0.0]) {
        close(actual, expected);
    }
    close(length(halfway.acceleration), 0.0);
}

#[test]
fn a_short_leg_is_timed_by_its_acceleration_and_reaches_it_exactly_at_both_peaks() {
    // s'' = 60t(1 - t)(1 - 2t) peaks where s''' = 60(1 - 6t + 6t²) = 0, at t = (3 ∓ √3)/6. There
    // t(1 - t) = 1/6 and 1 - 2t = ±1/√3, so s'' = ±10/√3, and 5 m at 1 m/s² takes T² = 10/√3 × 5.
    // Its speed alone would allow 1.875 × 5 / 10 = 0.94 s.
    let leg = QuinticLeg::new(Pose::default(), at([3.0, 4.0, 0.0], 0.0), 10.0, 1.0).unwrap();
    let duration = (50.0 / 3f64.sqrt()).sqrt();
    close(leg.duration(), duration);
    let speeding_up = leg.sample((3.0 - 3f64.sqrt()) / 6.0 * duration).unwrap();
    let slowing_down = leg.sample((3.0 + 3f64.sqrt()) / 6.0 * duration).unwrap();
    close(length(speeding_up.acceleration), 1.0);
    close(length(slowing_down.acceleration), 1.0);
    // Along the leg, north-east: forward first, then back.
    assert!(speeding_up.acceleration[0] > 0.0 && slowing_down.acceleration[0] < 0.0);
}

#[test]
fn neither_limit_is_passed_anywhere_along_it() {
    for (finish, max_speed, max_acceleration) in
        [([30.0, 40.0, 0.0], 2.0, 10.0), ([3.0, 4.0, 0.0], 10.0, 1.0), ([-7.0, 2.0, -12.0], 2.5, 0.7)]
    {
        let leg = QuinticLeg::new(Pose::default(), at(finish, 1.0), max_speed, max_acceleration).unwrap();
        for step in 0..=10_000 {
            let sample = leg.sample(leg.duration() * f64::from(step) / 10_000.0).unwrap();
            assert!(length(sample.velocity) <= max_speed * (1.0 + 1e-12), "{sample:?}");
            assert!(length(sample.acceleration) <= max_acceleration * (1.0 + 1e-12), "{sample:?}");
        }
    }
}

#[test]
fn it_starts_and_ends_at_rest_exactly_where_it_was_told_and_stays_there() {
    let (start, finish) = (at([1.0, -2.0, -3.0], 0.25), at([20.0, -5.0, -4.0], 0.75));
    let leg = QuinticLeg::new(start, finish, 4.0, 2.0).unwrap();
    let rest = |pose: Pose| Trajectory { position: pose.position, yaw: pose.yaw, ..Trajectory::default() };
    assert_eq!(leg.sample(0.0).unwrap(), rest(start));
    assert_eq!(leg.sample(leg.duration()).unwrap(), rest(finish));
    assert_eq!(leg.sample(leg.duration() + 10.0).unwrap(), rest(finish));
}

#[test]
fn position_and_yaw_follow_the_smoothstep_a_quarter_of_the_way_through() {
    // 10 m, at 1 m/s and 1 m/s²: 1.875 × 10 = 18.75 s, longer than √(10/√3 × 10) = 7.6 s.
    // At t = 1/4: s = (1/64)(10 - 15/4 + 6/16) = 0.103515625, s' = 30 (1/16)(9/16) / T =
    // 1.0546875 / 18.75 = 0.05625 per second, s'' = 60 (1/4)(3/4)(1/2) / T² = 0.016 per second².
    let leg = QuinticLeg::new(at([0.0; 3], 0.5), at([8.0, 0.0, -6.0], 1.5), 1.0, 1.0).unwrap();
    close(leg.duration(), 18.75);
    let quarter = leg.sample(18.75 / 4.0).unwrap();
    for (actual, expected) in [
        (quarter.position, [0.828125, 0.0, -0.62109375]),
        (quarter.velocity, [0.45, 0.0, -0.3375]),
        (quarter.acceleration, [0.128, 0.0, -0.096]),
    ] {
        for (actual, expected) in actual.into_iter().zip(expected) {
            close(actual, expected);
        }
    }
    close(quarter.yaw, 0.603515625);
    close(quarter.yaw_rate, 0.05625);
    close(quarter.yaw_acceleration, 0.016);
    // Its jerk jumps at both ends, so it is not smooth enough to have one.
    assert_eq!((quarter.jerk, quarter.snap), ([0.0; 3], [0.0; 3]));
}

#[test]
fn its_rates_are_the_derivatives_of_where_it_is() {
    let leg = QuinticLeg::new(at([2.0, 1.0, -1.0], -0.4), at([-6.0, 9.0, -8.0], 1.9), 3.0, 1.5).unwrap();
    let step = leg.duration() * 1e-6;
    for tenth in 1..10 {
        let time = leg.duration() * f64::from(tenth) / 10.0;
        let (before, now, after) =
            (leg.sample(time - step).unwrap(), leg.sample(time).unwrap(), leg.sample(time + step).unwrap());
        let rate = |before: f64, after: f64| (after - before) / (2.0 * step);
        for axis in 0..3 {
            assert!((rate(before.position[axis], after.position[axis]) - now.velocity[axis]).abs() < 1e-8);
            assert!((rate(before.velocity[axis], after.velocity[axis]) - now.acceleration[axis]).abs() < 1e-8);
        }
        assert!((rate(before.yaw, after.yaw) - now.yaw_rate).abs() < 1e-8);
        assert!((rate(before.yaw_rate, after.yaw_rate) - now.yaw_acceleration).abs() < 1e-8);
    }
}

#[test]
fn from_2_9_to_minus_2_9_it_turns_the_short_way_and_never_jumps() {
    for side in [1.0, -1.0] {
        let (start, finish) = (at([1.0, 1.0, -2.0], side * 2.9), at([-4.0, 6.0, -2.0], -side * 2.9));
        let leg = QuinticLeg::new(start, finish, 3.0, 2.0).unwrap();
        // 2π - 5.8 = 0.483 rad on, through the half turn, rather than 5.8 rad back.
        let end = side * (TAU - 2.9);
        close(leg.sample(leg.duration()).unwrap().yaw, end);
        let mut previous = start.yaw;
        for step in 0..=1000 {
            let sample = leg.sample(leg.duration() * f64::from(step) / 1000.0).unwrap();
            assert!(side * sample.yaw_rate >= 0.0, "{sample:?}");
            assert!(side * (sample.yaw - previous) >= 0.0 && (sample.yaw - previous).abs() < 0.01, "{sample:?}");
            previous = sample.yaw;
        }
        close(previous, end);
    }
}

#[test]
fn a_leg_with_nowhere_to_go_stands_still_and_a_whole_turn_is_no_turn() {
    for yaw in [0.0, 2.9] {
        let here = at([2.0, 3.0, -4.0], yaw);
        for finish in [here, at(here.position, yaw + TAU), at(here.position, yaw - 5.0 * TAU)] {
            let leg = QuinticLeg::new(here, finish, 3.0, 2.0).unwrap();
            assert_eq!(leg.duration(), 0.0);
            assert_eq!(leg.sample(0.0).unwrap(), Trajectory { position: here.position, yaw, ..Trajectory::default() });
        }
    }
}

#[test]
fn a_turn_with_no_length_to_turn_over_is_refused() {
    // Its time comes from its length, and its yaw follows the way along it: a turn where it
    // stands would take no time at all.
    let here = at([2.0, 3.0, -4.0], 0.0);
    assert_eq!(QuinticLeg::new(here, at(here.position, 1.0), 3.0, 2.0).unwrap_err(), Error::NoLength);
}

#[test]
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let (start, finish) = (Pose::default(), at([1.0, 0.0, 0.0], 0.0));
    let new = QuinticLeg::new;
    assert_eq!(new(at([f64::NAN, 0.0, 0.0], 0.0), finish, 3.0, 2.0).unwrap_err(), Error::NotFinite);
    assert_eq!(new(start, at([1.0, 0.0, 0.0], f64::INFINITY), 3.0, 2.0).unwrap_err(), Error::NotFinite);
    assert_eq!(new(start, finish, f64::INFINITY, 2.0).unwrap_err(), Error::NotFinite);
    assert_eq!(new(start, finish, 0.0, 2.0).unwrap_err(), Error::NotPositive);
    assert_eq!(new(start, finish, 3.0, -2.0).unwrap_err(), Error::NotPositive);
    assert_eq!(
        new(at([-f64::MAX, 0.0, 0.0], 0.0), at([f64::MAX, 0.0, 0.0], 0.0), 3.0, 2.0).unwrap_err(),
        Error::NotFinite
    );
    // Two finite headings whose difference is not.
    assert_eq!(new(at([0.0; 3], 1.7e308), at([1.0, 0.0, 0.0], -1.7e308), 3.0, 2.0).unwrap_err(), Error::NotFinite);
    let leg = new(start, finish, 3.0, 2.0).unwrap();
    assert_eq!(leg.sample(-0.001).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(f64::NAN).unwrap_err(), Error::NotFinite);
}
