//! A straight line at constant acceleration between two speeds, against its closed form.
use std::f64::consts::TAU;
use triq_algorithm_path_managers::{Error, LinearLeg, Pose};

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-12, "{actual} is not {expected}");
}

fn close_all(actual: [f64; 3], expected: [f64; 3]) {
    for (actual, expected) in actual.into_iter().zip(expected) {
        close(actual, expected);
    }
}

fn at(position: [f64; 3], yaw: f64) -> Pose {
    Pose { position, yaw }
}

/// 10 m north-east, 0.6 of it north and 0.8 east, turning 2 rad: 0.2 rad a metre.
fn finish() -> Pose {
    at([6.0, 8.0, 0.0], 2.0)
}

#[test]
fn it_takes_twice_its_length_over_the_sum_of_its_speeds() {
    // From 1 m/s to 4 m/s at constant acceleration, its mean speed is 2.5 m/s: 10 m takes 4 s,
    // and 3 m/s more in 4 s is 0.75 m/s².
    let leg = LinearLeg::new(Pose::default(), finish(), 1.0, 4.0).unwrap();
    close(leg.duration(), 4.0);
    // After 2 s it is 1 × 2 + 0.75 × 2² / 2 = 3.5 m along, at 1 + 0.75 × 2 = 2.5 m/s.
    let middle = leg.sample(2.0).unwrap();
    close_all(middle.position, [2.1, 2.8, 0.0]);
    close_all(middle.velocity, [1.5, 2.0, 0.0]);
    close_all(middle.acceleration, [0.45, 0.6, 0.0]);
    // Its yaw is 0.2 rad for each metre along: 0.7 rad, at 0.2 × 2.5 = 0.5 rad/s, which grows by
    // 0.2 × 0.75 = 0.15 rad/s².
    close(middle.yaw, 0.7);
    close(middle.yaw_rate, 0.5);
    close(middle.yaw_acceleration, 0.15);
    assert_eq!((middle.jerk, middle.snap), ([0.0; 3], [0.0; 3]));
}

#[test]
fn its_yaw_acceleration_is_the_rate_of_change_of_its_yaw_rate_and_not_zero() {
    // ROScopter reports zero. Yaw is 0.2 rad a metre times the distance along, so its rate is
    // 0.2 times the speed and its acceleration 0.2 times the acceleration.
    let leg = LinearLeg::new(Pose::default(), finish(), 1.0, 4.0).unwrap();
    let step = 1e-6;
    for time in [0.5, 1.3, 2.0, 3.7] {
        let (before, now, after) =
            (leg.sample(time - step).unwrap(), leg.sample(time).unwrap(), leg.sample(time + step).unwrap());
        let rate = |before: f64, after: f64| (after - before) / (2.0 * step);
        assert!((rate(before.yaw_rate, after.yaw_rate) - now.yaw_acceleration).abs() < 1e-8);
        assert!((rate(before.yaw, after.yaw) - now.yaw_rate).abs() < 1e-8);
        for axis in 0..3 {
            assert!((rate(before.position[axis], after.position[axis]) - now.velocity[axis]).abs() < 1e-8);
            assert!((rate(before.velocity[axis], after.velocity[axis]) - now.acceleration[axis]).abs() < 1e-8);
        }
        close(now.yaw_acceleration, 0.15);
    }
}

#[test]
fn at_one_speed_it_does_not_accelerate_and_braking_to_rest_ends_still() {
    let steady = LinearLeg::new(Pose::default(), finish(), 2.0, 2.0).unwrap();
    close(steady.duration(), 5.0);
    let middle = steady.sample(2.5).unwrap();
    close_all(middle.velocity, [1.2, 1.6, 0.0]);
    assert_eq!((middle.acceleration, middle.yaw_acceleration), ([0.0; 3], 0.0));
    // 2 m/s to rest over 10 m: a mean of 1 m/s, so 10 s, slowing by 0.2 m/s².
    let braking = LinearLeg::new(Pose::default(), finish(), 2.0, 0.0).unwrap();
    close(braking.duration(), 10.0);
    let end = braking.sample(10.0).unwrap();
    assert_eq!((end.position, end.yaw), (finish().position, finish().yaw));
    close_all(end.velocity, [0.0; 3]);
    close_all(end.acceleration, [-0.12, -0.16, 0.0]);
}

#[test]
fn it_ends_exactly_at_its_finish_at_its_finish_speed_and_cannot_be_sampled_after() {
    // It is moving when it ends: what comes after is for whoever made it to say.
    let leg = LinearLeg::new(Pose::default(), finish(), 1.0, 4.0).unwrap();
    let end = leg.sample(4.0).unwrap();
    assert_eq!((end.position, end.yaw), (finish().position, finish().yaw));
    close_all(end.velocity, [2.4, 3.2, 0.0]);
    let start = leg.sample(0.0).unwrap();
    assert_eq!((start.position, start.yaw), ([0.0; 3], 0.0));
    close_all(start.velocity, [0.6, 0.8, 0.0]);
    assert_eq!(leg.sample(4.0 + 1e-9).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(-1e-9).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(f64::NAN).unwrap_err(), Error::NotFinite);
    assert_eq!(leg.sample(f64::INFINITY).unwrap_err(), Error::NotFinite);
}

#[test]
fn starting_and_ending_at_rest_or_going_nowhere_is_refused() {
    // One constant acceleration cannot leave rest and come back to it.
    assert_eq!(LinearLeg::new(Pose::default(), finish(), 0.0, 0.0).unwrap_err(), Error::RestToRest);
    assert_eq!(LinearLeg::new(finish(), finish(), 1.0, 2.0).unwrap_err(), Error::NoLength);
}

#[test]
fn from_2_9_to_minus_2_9_it_turns_the_short_way() {
    for side in [1.0, -1.0] {
        let leg = LinearLeg::new(at([0.0; 3], side * 2.9), at([3.0, -4.0, 0.0], -side * 2.9), 1.0, 2.0).unwrap();
        close(leg.sample(leg.duration()).unwrap().yaw, side * (TAU - 2.9));
        for step in 0..=100 {
            let sample = leg.sample(leg.duration() * (f64::from(step) / 100.0)).unwrap();
            let turned = side * (sample.yaw - side * 2.9);
            assert!((0.0..=TAU - 5.8 + 1e-12).contains(&turned), "{sample:?}");
            assert!(side * sample.yaw_rate > 0.0, "{sample:?}");
        }
    }
}

#[test]
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let new = LinearLeg::new;
    assert_eq!(new(Pose::default(), finish(), -1.0, 2.0).unwrap_err(), Error::NotPositive);
    assert_eq!(new(Pose::default(), finish(), 1.0, f64::NAN).unwrap_err(), Error::NotFinite);
    assert_eq!(new(Pose::default(), at([6.0, 8.0, 0.0], f64::INFINITY), 1.0, 2.0).unwrap_err(), Error::NotFinite);
    assert_eq!(
        new(at([-f64::MAX, 0.0, 0.0], 0.0), at([f64::MAX, 0.0, 0.0], 0.0), 1.0, 2.0).unwrap_err(),
        Error::NotFinite
    );
    // So slow that it would take forever, and so fast that it would take no time.
    assert_eq!(new(Pose::default(), finish(), f64::MIN_POSITIVE, 0.0).unwrap_err(), Error::NotFinite);
    assert_eq!(new(Pose::default(), finish(), f64::MAX, f64::MAX).unwrap_err(), Error::NotFinite);
}
