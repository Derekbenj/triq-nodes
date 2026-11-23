//! Rest to rest by ROScopter's quintic smoothstep `s = t³(10 - 15t + 6t²)`, along a line and round
//! a turn, against its closed form.
use std::f64::consts::TAU;
use triq_algorithm_path_managers::{Error, Limits, Pose, QuinticLeg};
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

/// A speed and an acceleration, and yaw limits that the turns of these tests never reach.
fn moving(max_speed: f64, max_acceleration: f64) -> Limits {
    Limits { max_speed, max_acceleration, max_yaw_rate: 100.0, max_yaw_acceleration: 100.0 }
}

fn rest(pose: Pose) -> Trajectory {
    Trajectory { position: pose.position, yaw: pose.yaw, ..Trajectory::default() }
}

#[test]
fn a_long_leg_is_timed_by_its_speed_and_reaches_it_exactly_halfway() {
    // s' = 30t²(1 - t)² peaks halfway at 30/16 = 1.875, so 50 m at 2 m/s takes 1.875 × 50 / 2 =
    // 46.875 s. Its acceleration alone would allow √(10/√3 × 50 / 10) = 5.4 s.
    let leg = QuinticLeg::new(Pose::default(), at([30.0, 40.0, 0.0], 0.0), moving(2.0, 10.0)).unwrap();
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
    let leg = QuinticLeg::new(Pose::default(), at([3.0, 4.0, 0.0], 0.0), moving(10.0, 1.0)).unwrap();
    let duration = (50.0 / 3f64.sqrt()).sqrt();
    close(leg.duration(), duration);
    let speeding_up = leg.sample((3.0 - 3f64.sqrt()) / 6.0 * duration).unwrap();
    let slowing_down = leg.sample((3.0 + 3f64.sqrt()) / 6.0 * duration).unwrap();
    close(length(speeding_up.acceleration), 1.0);
    close(length(slowing_down.acceleration), 1.0);
    assert!(speeding_up.acceleration[0] > 0.0 && slowing_down.acceleration[0] < 0.0);
}

#[test]
fn a_turn_where_it_stands_is_timed_by_its_yaw_limits() {
    // A turn of 1 rad at 0.5 rad/s takes 1.875 × 1 / 0.5 = 3.75 s; its yaw acceleration of 2 rad/s²
    // alone would allow √(10/√3 × 1 / 2) = 1.7 s. Its yaw rate is 0.5 rad/s exactly halfway.
    let limits = Limits { max_speed: 3.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 2.0 };
    let here = at([1.0, 2.0, -3.0], 0.25);
    let leg = QuinticLeg::new(here, at(here.position, 1.25), limits).unwrap();
    close(leg.duration(), 3.75);
    let halfway = leg.sample(3.75 / 2.0).unwrap();
    assert_eq!((halfway.position, halfway.velocity), (here.position, [0.0; 3]));
    close(halfway.yaw, 0.75);
    close(halfway.yaw_rate, 0.5);
    assert_eq!(leg.sample(3.75).unwrap(), rest(at(here.position, 1.25)));
}

#[test]
fn a_short_leg_with_a_big_turn_is_timed_by_its_turn() {
    // 0.5 m and 3 rad. At 0.5 rad/s the turn takes 1.875 × 3 / 0.5 = 11.25 s, and at 1 rad/s²
    // √(10/√3 × 3) = 4.2 s; the line at 2 m/s and 2 m/s² would take under 1.2 s. So its yaw rate
    // reaches its limit halfway, and its speed only 1.875 × 0.5 / 11.25 = 0.083 m/s.
    let limits = Limits { max_speed: 2.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 1.0 };
    let leg = QuinticLeg::new(at([0.0; 3], 0.0), at([0.3, 0.4, 0.0], 3.0), limits).unwrap();
    close(leg.duration(), 11.25);
    let halfway = leg.sample(11.25 / 2.0).unwrap();
    close(halfway.yaw_rate, 0.5);
    close(length(halfway.velocity), 1.875 * 0.5 / 11.25);
}

#[test]
fn a_long_leg_with_a_small_turn_is_timed_by_its_length() {
    // 40 m at 2 m/s takes 1.875 × 40 / 2 = 37.5 s; a turn of 0.2 rad over that peaks at
    // 1.875 × 0.2 / 37.5 = 0.01 rad/s, far below 0.5.
    let limits = Limits { max_speed: 2.0, max_acceleration: 1.0, max_yaw_rate: 0.5, max_yaw_acceleration: 1.0 };
    let leg = QuinticLeg::new(at([0.0; 3], 0.0), at([24.0, 32.0, 0.0], 0.2), limits).unwrap();
    close(leg.duration(), 37.5);
    let halfway = leg.sample(37.5 / 2.0).unwrap();
    close(length(halfway.velocity), 2.0);
    close(halfway.yaw_rate, 0.01);
}

#[test]
fn a_millimetre_that_turns_a_lot_turns_no_faster_than_its_limit() {
    // Its yaw once followed its millimetre, at 37 rad/s. Now 1.5 rad at 0.5 rad/s takes 5.625 s.
    let limits = Limits { max_speed: 3.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 0.5 };
    let leg = QuinticLeg::new(at([0.0; 3], 0.0), at([0.001, 0.0, 0.0], 1.5), limits).unwrap();
    close(leg.duration(), 5.625);
    for step in 0..=1000 {
        let sample = leg.sample(leg.duration() * f64::from(step) / 1000.0).unwrap();
        assert!(sample.yaw_rate.abs() <= 0.5 * (1.0 + 1e-12), "{sample:?}");
        assert!(sample.yaw_acceleration.abs() <= 0.5 * (1.0 + 1e-12), "{sample:?}");
    }
}

#[test]
fn no_limit_is_passed_anywhere_along_it() {
    let limits = Limits { max_speed: 2.5, max_acceleration: 0.7, max_yaw_rate: 0.4, max_yaw_acceleration: 0.3 };
    for (finish, yaw) in [([30.0, 40.0, 0.0], 1.0), ([3.0, 4.0, 0.0], -2.5), ([-7.0, 2.0, -12.0], 0.3), ([0.0; 3], 3.0)]
    {
        let leg = QuinticLeg::new(Pose::default(), at(finish, yaw), limits).unwrap();
        for step in 0..=10_000 {
            let sample = leg.sample(leg.duration() * f64::from(step) / 10_000.0).unwrap();
            assert!(length(sample.velocity) <= 2.5 * (1.0 + 1e-12), "{sample:?}");
            assert!(length(sample.acceleration) <= 0.7 * (1.0 + 1e-12), "{sample:?}");
            assert!(sample.yaw_rate.abs() <= 0.4 * (1.0 + 1e-12), "{sample:?}");
            assert!(sample.yaw_acceleration.abs() <= 0.3 * (1.0 + 1e-12), "{sample:?}");
        }
    }
}

#[test]
fn it_starts_and_ends_at_rest_exactly_where_it_was_told_and_stays_there() {
    let (start, finish) = (at([1.0, -2.0, -3.0], 0.25), at([20.0, -5.0, -4.0], 0.75));
    let leg = QuinticLeg::new(start, finish, moving(4.0, 2.0)).unwrap();
    assert_eq!(leg.sample(0.0).unwrap(), rest(start));
    assert_eq!(leg.sample(leg.duration()).unwrap(), rest(finish));
    assert_eq!(leg.sample(leg.duration() + 10.0).unwrap(), rest(finish));
    assert_eq!(leg.finish(), finish);
}

#[test]
fn position_and_yaw_follow_the_smoothstep_a_quarter_of_the_way_through() {
    // 10 m, at 1 m/s and 1 m/s²: 1.875 × 10 = 18.75 s, longer than √(10/√3 × 10) = 7.6 s.
    // At t = 1/4: s = (1/64)(10 - 15/4 + 6/16) = 0.103515625, s' = 30 (1/16)(9/16) / T =
    // 1.0546875 / 18.75 = 0.05625 per second, s'' = 60 (1/4)(3/4)(1/2) / T² = 0.016 per second².
    let leg = QuinticLeg::new(at([0.0; 3], 0.5), at([8.0, 0.0, -6.0], 1.5), moving(1.0, 1.0)).unwrap();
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
    let limits = Limits { max_speed: 3.0, max_acceleration: 1.5, max_yaw_rate: 0.3, max_yaw_acceleration: 0.2 };
    let leg = QuinticLeg::new(at([2.0, 1.0, -1.0], -0.4), at([-6.0, 9.0, -8.0], 1.9), limits).unwrap();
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
        let leg = QuinticLeg::new(start, finish, moving(3.0, 2.0)).unwrap();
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
fn with_nowhere_to_go_and_whole_turns_to_make_it_takes_no_time() {
    // Whole turns are no turn, even when rounding leaves a few ulps of one: from these three yaws,
    // a turn back by 2π comes back as a turn of 9e-16 or 1.8e-15 rad.
    let rounded = [-4.898619485211566, -9.957878932977787, -5.566166674539299];
    for yaw in (0..1000).map(|step| -10.0 + 0.02 * f64::from(step)).chain(rounded) {
        let here = at([2.0, 3.0, -4.0], yaw);
        for finish in
            [here, at(here.position, yaw + TAU), at(here.position, yaw - TAU), at(here.position, yaw - 3.0 * TAU)]
        {
            let leg = QuinticLeg::new(here, finish, moving(3.0, 2.0)).unwrap();
            assert_eq!(leg.duration(), 0.0, "{finish:?} from {here:?}");
            assert_eq!(leg.sample(0.0).unwrap(), rest(here));
        }
    }
}

#[test]
fn a_length_too_small_for_its_positions_to_hold_is_no_length() {
    // A thousand kilometres out, positions are 1.2e-10 m apart: a line of a few of those has no
    // positions along it, and is no line. It takes no time and ends exactly where it was told.
    let start = at([1e6, 0.0, 0.0], 0.0);
    let finish = at([1e6 + 3e-10, 0.0, 0.0], 0.0);
    let leg = QuinticLeg::new(start, finish, moving(3.0, 2.0)).unwrap();
    assert_eq!(leg.duration(), 0.0);
    assert_eq!(leg.sample(0.0).unwrap(), rest(finish));
    // A micrometre there is a length, timed by it: √(10/√3 × 1e-6 / 2) s.
    let micrometre = QuinticLeg::new(start, at([1e6 + 1e-6, 0.0, 0.0], 0.0), moving(3.0, 2.0)).unwrap();
    let line = (1e6 + 1e-6) - 1e6;
    close(micrometre.duration(), (10.0 / 3f64.sqrt() * line / 2.0).sqrt());
    // Turning there, it turns where it starts and is at its finish when it ends.
    let turning =
        QuinticLeg::new(start, at([1e6 + 3e-10, 0.0, 0.0], 1.0), Limits { max_yaw_rate: 0.5, ..moving(3.0, 2.0) });
    let turning = turning.unwrap();
    close(turning.duration(), 1.875 / 0.5);
    let halfway = turning.sample(turning.duration() / 2.0).unwrap();
    assert_eq!((halfway.position, halfway.velocity, halfway.acceleration), (start.position, [0.0; 3], [0.0; 3]));
    assert_eq!(turning.sample(turning.duration()).unwrap(), rest(at([1e6 + 3e-10, 0.0, 0.0], 1.0)));
}

#[test]
fn a_line_or_a_turn_too_small_to_hold_or_to_time_is_none() {
    // A thousand kilometres out, positions are 2⁻³³ m apart, and 4ε times there is 7.6 of those:
    // a line of 7 is none, and of 8 is a line.
    let step = 2f64.powi(-33);
    let start = at([1e6, 0.0, 0.0], 0.0);
    let seven = QuinticLeg::new(start, at([1e6 + 7.0 * step, 0.0, 0.0], 0.0), moving(3.0, 2.0)).unwrap();
    assert_eq!(seven.duration(), 0.0);
    let eight = QuinticLeg::new(start, at([1e6 + 8.0 * step, 0.0, 0.0], 0.0), moving(3.0, 2.0)).unwrap();
    assert!(eight.duration() > 0.0);
    // Near nothing, a turn of a trillionth of a radian is too small to time: 5e-13 rad is none and
    // 2e-12 is a turn. So are turns of 1e-300 and 1e-310 rad, which would time to nothing.
    let limits = Limits { max_yaw_rate: 0.5, max_yaw_acceleration: 0.5, ..moving(3.0, 2.0) };
    for (yaw, turns) in [(5e-13, false), (2e-12, true), (1e-300, false), (1e-310, false)] {
        let leg = QuinticLeg::new(Pose::default(), at([0.0; 3], yaw), limits).unwrap();
        assert_eq!(leg.duration() > 0.0, turns, "{yaw}");
        let middle = leg.sample(leg.duration() / 2.0).unwrap();
        assert!(middle.yaw.is_finite() && middle.yaw_rate.is_finite() && middle.yaw_acceleration.is_finite());
    }
}

#[test]
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let (start, finish) = (Pose::default(), at([1.0, 0.0, 0.0], 0.0));
    let limits = moving(3.0, 2.0);
    let new = QuinticLeg::new;
    assert_eq!(new(at([f64::NAN, 0.0, 0.0], 0.0), finish, limits).unwrap_err(), Error::NotFinite);
    assert_eq!(new(start, at([1.0, 0.0, 0.0], f64::INFINITY), limits).unwrap_err(), Error::NotFinite);
    // A limit that is not a finite number more than zero is refused by its name and value.
    let infinite = new(start, finish, Limits { max_speed: f64::INFINITY, ..limits }).unwrap_err();
    assert_eq!(infinite, Error::Limit { name: "max_speed", value: f64::INFINITY });
    let none = new(start, finish, Limits { max_speed: 0.0, ..limits }).unwrap_err();
    assert_eq!(none, Error::Limit { name: "max_speed", value: 0.0 });
    let negative = new(start, finish, Limits { max_acceleration: -2.0, ..limits }).unwrap_err();
    assert_eq!(negative, Error::Limit { name: "max_acceleration", value: -2.0 });
    let none = new(start, finish, Limits { max_yaw_rate: 0.0, ..limits }).unwrap_err();
    assert_eq!(none, Error::Limit { name: "max_yaw_rate", value: 0.0 });
    let nan = new(start, finish, Limits { max_yaw_acceleration: f64::NAN, ..limits }).unwrap_err();
    assert!(matches!(nan, Error::Limit { name: "max_yaw_acceleration", value } if value.is_nan()), "{nan:?}");
    let far = new(at([-f64::MAX, 0.0, 0.0], 0.0), at([f64::MAX, 0.0, 0.0], 0.0), limits);
    assert_eq!(far.unwrap_err(), Error::NotFinite);
    // Two finite headings whose difference is not.
    assert_eq!(new(at([0.0; 3], 1.7e308), at([1.0, 0.0, 0.0], -1.7e308), limits).unwrap_err(), Error::NotFinite);
    let leg = new(start, finish, limits).unwrap();
    assert_eq!(leg.sample(-0.001).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(f64::NAN).unwrap_err(), Error::NotFinite);
}
