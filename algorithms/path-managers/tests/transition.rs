//! From a moving start to rest at a place, as a quintic in Bernstein form whose duration is
//! grown until its whole curve keeps its limits.
use std::f64::consts::TAU;
use triq_algorithm_path_managers::{Error, Pose, QuinticTransition};
use triq_message_types::Trajectory;

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!((actual - expected).abs() < tolerance, "{actual} is not {expected}");
}

fn moving() -> Trajectory {
    Trajectory {
        position: [2.0, 1.0, -5.0],
        velocity: [0.8, 0.6, 0.0],
        acceleration: [0.2, -0.1, 0.05],
        yaw: 1.0,
        yaw_rate: -0.2,
        yaw_acceleration: 0.05,
        ..Trajectory::default()
    }
}

fn target() -> Pose {
    Pose { position: [10.0, -3.0, -6.0], yaw: 0.4 }
}

/// The quintic from 0 that leaves at `velocity` and `acceleration` and comes to rest at `end`
/// after `duration`, in powers of u = t/T: worked out by hand, not from control points.
/// c₁ = vT and c₂ = aT²/2 match the start. Coming to rest at the end is c₃ + c₄ + c₅ = R₀,
/// 3c₃ + 4c₄ + 5c₅ = R₁ and 6c₃ + 12c₄ + 20c₅ = R₂, with R₀ = end - c₁ - c₂, R₁ = -c₁ - 2c₂
/// and R₂ = -2c₂, whose solution is c₃ = 10R₀ - 4R₁ + R₂/2, c₄ = -15R₀ + 7R₁ - R₂ and
/// c₅ = 6R₀ - 3R₁ + R₂/2.
fn powers(end: f64, velocity: f64, acceleration: f64, duration: f64) -> [f64; 6] {
    let (c1, c2) = (velocity * duration, acceleration * duration * duration / 2.0);
    let (r0, r1, r2) = (end - c1 - c2, -c1 - 2.0 * c2, -2.0 * c2);
    [0.0, c1, c2, 10.0 * r0 - 4.0 * r1 + r2 / 2.0, -15.0 * r0 + 7.0 * r1 - r2, 6.0 * r0 - 3.0 * r1 + r2 / 2.0]
}

/// The value, rate and acceleration at `u` of the polynomial with `powers`, lasting `duration`.
fn at(powers: [f64; 6], u: f64, duration: f64) -> [f64; 3] {
    let value = (0..6).map(|k| powers[k] * u.powi(k as i32)).sum();
    let rate: f64 = (1..6).map(|k| k as f64 * powers[k] * u.powi(k as i32 - 1)).sum();
    let change: f64 = (2..6).map(|k| (k * (k - 1)) as f64 * powers[k] * u.powi(k as i32 - 2)).sum();
    [value, rate / duration, change / duration.powi(2)]
}

#[test]
fn it_leaves_its_start_as_it_was_moving() {
    let leg = QuinticTransition::new(moving(), target(), 2.5, 1.5).unwrap();
    let first = leg.sample(0.0).unwrap();
    let start = moving();
    assert_eq!((first.position, first.yaw), (start.position, start.yaw));
    for axis in 0..3 {
        close(first.velocity[axis], start.velocity[axis], 1e-12);
        close(first.acceleration[axis], start.acceleration[axis], 1e-12);
    }
    close(first.yaw_rate, start.yaw_rate, 1e-12);
    close(first.yaw_acceleration, start.yaw_acceleration, 1e-12);
}

#[test]
fn it_comes_to_rest_exactly_at_its_target_and_stays() {
    let leg = QuinticTransition::new(moving(), target(), 2.5, 1.5).unwrap();
    let rest = Trajectory { position: target().position, yaw: target().yaw, ..Trajectory::default() };
    assert_eq!(leg.sample(leg.duration()).unwrap(), rest);
    assert_eq!(leg.sample(leg.duration() + 3.0).unwrap(), rest);
    // The curve itself comes to rest there: a millionth of the leg before the end it is a
    // millionth cubed from the target, a millionth squared from still, and a millionth from
    // accelerating not at all.
    let last = leg.sample(leg.duration() * (1.0 - 1e-6)).unwrap();
    assert!(length(std::array::from_fn(|axis| last.position[axis] - rest.position[axis])) < 1e-12);
    assert!(length(last.velocity) < 1e-9 && length(last.acceleration) < 1e-4, "{last:?}");
}

#[test]
fn it_is_the_quintic_that_matches_its_start_and_comes_to_rest() {
    let (start, finish) = (moving(), target());
    let leg = QuinticTransition::new(start, finish, 2.5, 1.5).unwrap();
    let duration = leg.duration();
    for tenth in 1..10 {
        let u = f64::from(tenth) / 10.0;
        let sample = leg.sample(u * duration).unwrap();
        for axis in 0..3 {
            let line = finish.position[axis] - start.position[axis];
            let power = powers(line, start.velocity[axis], start.acceleration[axis], duration);
            let [position, velocity, acceleration] = at(power, u, duration);
            close(sample.position[axis], start.position[axis] + position, 1e-9);
            close(sample.velocity[axis], velocity, 1e-9);
            close(sample.acceleration[axis], acceleration, 1e-9);
        }
        let power = powers(finish.yaw - start.yaw, start.yaw_rate, start.yaw_acceleration, duration);
        let [yaw, yaw_rate, yaw_acceleration] = at(power, u, duration);
        close(sample.yaw, start.yaw + yaw, 1e-9);
        close(sample.yaw_rate, yaw_rate, 1e-9);
        close(sample.yaw_acceleration, yaw_acceleration, 1e-9);
        assert_eq!((sample.jerk, sample.snap), ([0.0; 3], [0.0; 3]));
    }
}

#[test]
fn from_rest_it_is_the_quintic_smoothstep() {
    // Control points 0, 0, 0, 1, 1, 1 are 10u³ - 15u⁴ + 6u⁵.
    let still = Trajectory { position: [1.0, 2.0, -3.0], yaw: 0.5, ..Trajectory::default() };
    let leg = QuinticTransition::new(still, target(), 2.0, 1.0).unwrap();
    for tenth in 1..10 {
        let u = f64::from(tenth) / 10.0;
        let s = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
        let sample = leg.sample(u * leg.duration()).unwrap();
        for axis in 0..3 {
            close(
                sample.position[axis],
                still.position[axis] + s * (target().position[axis] - still.position[axis]),
                1e-12,
            );
        }
        close(sample.yaw, 0.5 + s * (0.4 - 0.5), 1e-12);
    }
}

#[test]
fn its_duration_is_its_estimate_grown_by_quarters_and_it_keeps_its_limits_throughout() {
    // The estimate is the longer of a quintic leg's time over the 9 m, here 1.875 × 9 / 2.5 =
    // 6.75 s as its acceleration would allow √(10/√3 × 9 / 1.5) = 5.9 s, and the time to stop
    // from 1 m/s at full braking, 1 / 1.5 s.
    let (start, finish) = (moving(), target());
    let leg = QuinticTransition::new(start, finish, 2.5, 1.5).unwrap();
    let estimate = (1.875 * 9.0 / 2.5_f64).max((10.0 / 3f64.sqrt() * 9.0 / 1.5).sqrt());
    let growths = (leg.duration() / estimate).ln() / 1.25f64.ln();
    assert!(
        (growths - growths.round()).abs() < 1e-9 && growths.round() >= 0.0,
        "{} s from {estimate} s",
        leg.duration()
    );
    for step in 0..=10_000 {
        let sample = leg.sample(leg.duration() * f64::from(step) / 10_000.0).unwrap();
        assert!(length(sample.velocity) <= 2.5, "{sample:?}");
        assert!(length(sample.acceleration) <= 1.5, "{sample:?}");
    }
}

#[test]
fn a_first_guess_too_short_grows_by_a_quarter_at_a_time() {
    // Going north at 1.5 m/s and to stop where it is: no distance, so the estimate is the time to
    // stop at full braking, 1.5 / 1.5 = 1 s. Over 1 s, by `powers`, it is 1.5u - 9u³ + 12u⁴ -
    // 4.5u⁵, whose acceleration -54u + 144u² - 90u³ is -5.9 m/s² a quarter of the way: far past
    // 1.5, so that 1 s fails and the duration is 1 s grown by a quarter at least once.
    let start = Trajectory { velocity: [1.5, 0.0, 0.0], ..Trajectory::default() };
    let leg = QuinticTransition::new(start, Pose::default(), 2.5, 1.5).unwrap();
    let growths = leg.duration().ln() / 1.25f64.ln();
    assert!((growths - growths.round()).abs() < 1e-9 && growths.round() >= 1.0, "{} s", leg.duration());
    for step in 0..=10_000 {
        let sample = leg.sample(leg.duration() * f64::from(step) / 10_000.0).unwrap();
        assert!(length(sample.velocity) <= 2.5 && length(sample.acceleration) <= 1.5, "{sample:?}");
    }
}

#[test]
fn a_start_that_must_break_a_limit_whatever_the_duration_finds_none() {
    // At its speed limit and speeding up: it is over the limit at once, however long it takes.
    let racing = Trajectory { velocity: [2.5, 0.0, 0.0], acceleration: [0.5, 0.0, 0.0], ..Trajectory::default() };
    assert_eq!(QuinticTransition::new(racing, target(), 2.5, 1.5).unwrap_err(), Error::NoDuration);
}

#[test]
fn a_start_already_past_its_limits_is_refused() {
    let fast = Trajectory { velocity: [2.0, 1.6, 0.0], ..Trajectory::default() };
    assert_eq!(QuinticTransition::new(fast, target(), 2.5, 1.5).unwrap_err(), Error::StartBeyondLimits);
    let hard = Trajectory { acceleration: [0.0, 0.0, 1.51], ..Trajectory::default() };
    assert_eq!(QuinticTransition::new(hard, target(), 2.5, 1.5).unwrap_err(), Error::StartBeyondLimits);
}

#[test]
fn moving_away_from_where_it_must_stop_it_goes_on_and_comes_back() {
    let start = Trajectory { velocity: [1.5, 0.0, 0.0], ..Trajectory::default() };
    let leg = QuinticTransition::new(start, Pose::default(), 2.5, 1.5).unwrap();
    let furthest = (0..=1000)
        .map(|step| leg.sample(leg.duration() * f64::from(step) / 1000.0).unwrap().position[0])
        .fold(0.0, f64::max);
    assert!(furthest > 0.0);
    assert_eq!(leg.sample(leg.duration()).unwrap(), Trajectory::default());
}

#[test]
fn turning_where_it_stands_takes_its_speed_over_its_acceleration() {
    // With no distance and no speed to time it by, it takes 2.5 / 1.5 s, and its yaw follows
    // the smoothstep without a jump.
    let still = Trajectory { position: [1.0, 2.0, -3.0], ..Trajectory::default() };
    let finish = Pose { position: still.position, yaw: 1.0 };
    let leg = QuinticTransition::new(still, finish, 2.5, 1.5).unwrap();
    close(leg.duration(), 2.5 / 1.5, 1e-12);
    let middle = leg.sample(leg.duration() / 2.0).unwrap();
    assert_eq!(middle.position, still.position);
    close(middle.yaw, 0.5, 1e-12);
    close(middle.yaw_rate, 1.875 / leg.duration(), 1e-12);
}

#[test]
fn from_2_9_to_minus_2_9_it_turns_the_short_way_and_never_jumps() {
    for side in [1.0, -1.0] {
        let start = Trajectory { velocity: [0.3, 0.2, 0.0], yaw: side * 2.9, ..Trajectory::default() };
        let finish = Pose { position: [7.0, 2.0, -3.0], yaw: -side * 2.9 };
        let leg = QuinticTransition::new(start, finish, 3.0, 2.0).unwrap();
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
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let new = QuinticTransition::new;
    let bad = Trajectory { yaw_rate: f64::NAN, ..Trajectory::default() };
    assert_eq!(new(bad, target(), 2.5, 1.5).unwrap_err(), Error::NotFinite);
    let bad = Trajectory { acceleration: [0.0, f64::INFINITY, 0.0], ..Trajectory::default() };
    assert_eq!(new(bad, target(), 2.5, 1.5).unwrap_err(), Error::NotFinite);
    assert_eq!(new(moving(), Pose { yaw: f64::NAN, ..target() }, 2.5, 1.5).unwrap_err(), Error::NotFinite);
    assert_eq!(new(moving(), target(), 0.0, 1.5).unwrap_err(), Error::NotPositive);
    assert_eq!(new(moving(), target(), 2.5, -1.0).unwrap_err(), Error::NotPositive);
    let leg = new(moving(), target(), 2.5, 1.5).unwrap();
    assert_eq!(leg.sample(-0.5).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(f64::INFINITY).unwrap_err(), Error::NotFinite);
}
