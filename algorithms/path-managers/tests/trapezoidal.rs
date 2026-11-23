//! Rest to rest at its limits: speed up, cruise, slow down, along a line and round a turn.
use std::f64::consts::TAU;
use triq_algorithm_path_managers::{Error, Limits, Pose, TrapezoidalLeg};
use triq_message_types::Trajectory;

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-12, "{actual} is not {expected}");
}

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn at(position: [f64; 3], yaw: f64) -> Pose {
    Pose { position, yaw }
}

fn east(metres: f64) -> Pose {
    at([0.0, metres, 0.0], 0.0)
}

/// A speed and an acceleration, and yaw limits that the turns of these tests never reach.
fn moving(max_speed: f64, max_acceleration: f64) -> Limits {
    Limits { max_speed, max_acceleration, max_yaw_rate: 100.0, max_yaw_acceleration: 100.0 }
}

#[test]
fn a_long_leg_speeds_up_cruises_and_slows_down_at_its_limits() {
    // 12 m east at up to 3 m/s and 1.5 m/s². Reaching 3 m/s takes 2 s and 3 m, and so does
    // stopping, which leaves 6 m to cruise in 2 s: 6 s, which is also 12/3 + 3/1.5.
    let leg = TrapezoidalLeg::new(Pose::default(), east(12.0), moving(3.0, 1.5)).unwrap();
    close(leg.duration(), 6.0);
    for (time, east, speed, acceleration) in [
        (0.0, 0.0, 0.0, 1.5),
        (1.0, 0.75, 1.5, 1.5),
        (2.0, 3.0, 3.0, 0.0),
        (3.0, 6.0, 3.0, 0.0),
        (4.0, 9.0, 3.0, -1.5),
        (5.0, 11.25, 1.5, -1.5),
        (6.0, 12.0, 0.0, 0.0),
        (8.0, 12.0, 0.0, 0.0),
    ] {
        let sample = leg.sample(time).unwrap();
        close(sample.position[1], east);
        close(sample.velocity[1], speed);
        close(sample.acceleration[1], acceleration);
        assert_eq!([sample.position[0], sample.position[2], sample.velocity[0], sample.velocity[2]], [0.0; 4]);
    }
}

#[test]
fn a_short_leg_never_reaches_its_speed_limit_and_does_not_cruise() {
    // 2 m at up to 3 m/s and 2 m/s². Speeding up for half the way and slowing down for the
    // other half, it peaks at √(2 × 2) = 2 m/s after 1 s, short of 3 m/s: 2 s in all.
    let leg = TrapezoidalLeg::new(Pose::default(), east(2.0), moving(3.0, 2.0)).unwrap();
    close(leg.duration(), 2.0);
    for (time, east, speed, acceleration) in
        [(0.5, 0.25, 1.0, 2.0), (1.0, 1.0, 2.0, -2.0), (1.5, 1.75, 1.0, -2.0), (2.0, 2.0, 0.0, 0.0)]
    {
        let sample = leg.sample(time).unwrap();
        close(sample.position[1], east);
        close(sample.velocity[1], speed);
        close(sample.acceleration[1], acceleration);
    }
}

#[test]
fn the_two_shapes_meet_where_the_speed_limit_is_just_reached() {
    // At 3 m/s and 2 m/s², a leg of 3²/2 = 4.5 m just reaches 3 m/s halfway, after 1.5 s: 3 s,
    // as 2√(4.5/2) for a short leg and 4.5/3 + 3/2 for a long one.
    for length in [4.5 * (1.0 - 1e-9), 4.5, 4.5 * (1.0 + 1e-9)] {
        let leg = TrapezoidalLeg::new(Pose::default(), east(length), moving(3.0, 2.0)).unwrap();
        assert!((leg.duration() - 3.0).abs() < 1e-8, "{length} m takes {} s", leg.duration());
        assert!((leg.sample(leg.duration() / 2.0).unwrap().velocity[1] - 3.0).abs() < 1e-8);
    }
}

#[test]
fn a_turn_where_it_stands_speeds_up_cruises_and_slows_its_turn() {
    // 1 rad at up to 0.5 rad/s and 0.5 rad/s². Reaching 0.5 rad/s takes 1 s and 0.25 rad, and
    // so does stopping, which leaves 0.5 rad to turn at 0.5 rad/s in 1 s: 3 s in all.
    let limits = Limits { max_speed: 3.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 0.5 };
    let here = at([1.0, 2.0, -3.0], 0.0);
    let leg = TrapezoidalLeg::new(here, at(here.position, 1.0), limits).unwrap();
    close(leg.duration(), 3.0);
    for (time, yaw, yaw_rate, yaw_acceleration) in
        [(0.5, 0.0625, 0.25, 0.5), (1.5, 0.5, 0.5, 0.0), (2.5, 0.9375, 0.25, -0.5), (3.0, 1.0, 0.0, 0.0)]
    {
        let sample = leg.sample(time).unwrap();
        close(sample.yaw, yaw);
        close(sample.yaw_rate, yaw_rate);
        close(sample.yaw_acceleration, yaw_acceleration);
        assert_eq!((sample.position, sample.velocity), (here.position, [0.0; 3]));
    }
}

#[test]
fn a_short_leg_with_a_big_turn_cruises_at_its_yaw_rate() {
    // 0.5 m and 3 rad, at 2 m/s and 2 m/s², 0.5 rad/s and 1 rad/s². The fraction of the way
    // s may change at most min(2/0.5, 0.5/3) = 1/6 a second, and its rate at most
    // min(2/0.5, 1/3) = 1/3 a second²: so it speeds up for 0.5 s, cruises to 6 s, and slows for
    // 0.5 s: 6.5 s, turning at 0.5 rad/s and going at 1/12 m/s while it cruises.
    let limits = Limits { max_speed: 2.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 1.0 };
    let leg = TrapezoidalLeg::new(at([0.0; 3], 0.0), at([0.3, 0.4, 0.0], 3.0), limits).unwrap();
    close(leg.duration(), 6.5);
    let cruising = leg.sample(3.0).unwrap();
    close(cruising.yaw_rate, 0.5);
    close(length(cruising.velocity), 0.5 / 6.0);
}

#[test]
fn where_its_pieces_join_its_position_and_velocity_do_not_jump() {
    // Its acceleration does, from 1.5 to 0 and from 0 to -1.5 m/s²: a trapezoid has no jerk limit.
    let leg = TrapezoidalLeg::new(Pose::default(), east(12.0), moving(3.0, 1.5)).unwrap();
    let gap = 1e-9;
    for join in [2.0, 4.0] {
        let (before, after) = (leg.sample(join - gap).unwrap(), leg.sample(join + gap).unwrap());
        assert!((after.position[1] - before.position[1] - 3.0 * 2.0 * gap).abs() < 1e-12);
        assert!((after.velocity[1] - before.velocity[1]).abs() <= 1.5 * 2.0 * gap + 1e-12);
    }
    let (before, after) = (leg.sample(2.0 - gap).unwrap(), leg.sample(2.0 + gap).unwrap());
    assert_eq!((before.acceleration[1], after.acceleration[1]), (1.5, 0.0));
}

#[test]
fn its_rates_are_the_derivatives_of_where_it_is_inside_each_piece() {
    let leg = TrapezoidalLeg::new(at([1.0, 2.0, -3.0], 0.2), at([-5.0, 10.0, -9.0], 1.4), moving(2.0, 1.0)).unwrap();
    let step = 1e-6;
    // Pieces join after 2 s and 2 s before the end; these times are clear of both.
    for time in [0.4, 1.3, 3.0, leg.duration() - 1.5, leg.duration() - 0.2] {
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
fn in_three_dimensions_it_keeps_every_limit_and_turns_in_step_with_the_way_along() {
    // 3² + 4² + 12² = 13², turning 1.3 rad: 0.1 rad a metre, so its yaw rate is 0.1 times its
    // speed and its yaw acceleration 0.1 times its acceleration along the way.
    let limits = Limits { max_speed: 2.5, max_acceleration: 0.7, max_yaw_rate: 0.3, max_yaw_acceleration: 0.2 };
    let finish = at([3.0, -4.0, -12.0], 1.3);
    let leg = TrapezoidalLeg::new(Pose::default(), finish, limits).unwrap();
    let along = [3.0 / 13.0, -4.0 / 13.0, -12.0 / 13.0];
    for step in 0..=1000 {
        let sample = leg.sample(leg.duration() * f64::from(step) / 1000.0).unwrap();
        assert!(length(sample.velocity) <= 2.5 * (1.0 + 1e-12));
        assert!(length(sample.acceleration) <= 0.7 * (1.0 + 1e-12));
        assert!(sample.yaw_rate.abs() <= 0.3 * (1.0 + 1e-12) && sample.yaw_acceleration.abs() <= 0.2 * (1.0 + 1e-12));
        let accelerating: f64 = (0..3).map(|axis| sample.acceleration[axis] * along[axis]).sum();
        assert!((sample.yaw_rate - 0.1 * length(sample.velocity)).abs() < 1e-12);
        assert!((sample.yaw_acceleration - 0.1 * accelerating).abs() < 1e-12);
    }
    let rest = Trajectory { position: finish.position, yaw: finish.yaw, ..Trajectory::default() };
    assert_eq!(leg.sample(leg.duration()).unwrap(), rest);
    assert_eq!(leg.finish(), finish);
}

#[test]
fn from_2_9_to_minus_2_9_it_turns_the_short_way_and_never_jumps() {
    for side in [1.0, -1.0] {
        let leg =
            TrapezoidalLeg::new(at([0.0; 3], side * 2.9), at([7.0, 2.0, -3.0], -side * 2.9), moving(3.0, 2.0)).unwrap();
        close(leg.sample(leg.duration()).unwrap().yaw, side * (TAU - 2.9));
        let mut previous = side * 2.9;
        for step in 0..=1000 {
            let sample = leg.sample(leg.duration() * f64::from(step) / 1000.0).unwrap();
            assert!(side * sample.yaw_rate >= 0.0, "{sample:?}");
            assert!(side * (sample.yaw - previous) >= 0.0 && (sample.yaw - previous).abs() < 0.01, "{sample:?}");
            previous = sample.yaw;
        }
    }
}

#[test]
fn with_nowhere_to_go_it_takes_no_time() {
    let leg = TrapezoidalLeg::new(east(2.0), east(2.0), moving(1.0, 1.0)).unwrap();
    assert_eq!(leg.duration(), 0.0);
    assert_eq!(leg.sample(3.0).unwrap(), Trajectory { position: east(2.0).position, ..Trajectory::default() });
    let whole_turn = TrapezoidalLeg::new(east(2.0), at(east(2.0).position, TAU), moving(1.0, 1.0)).unwrap();
    assert_eq!(whole_turn.duration(), 0.0);
}

#[test]
fn a_length_too_small_for_its_positions_to_hold_takes_no_time_and_one_just_larger_keeps_its_limits() {
    // A thousand kilometres out, positions are 1.2e-10 m apart. A line of a few of those has no
    // positions along it: no line. One of a micrometre is a line, and its acceleration is held.
    let start = at([1e6, 0.0, 0.0], 0.0);
    let none = TrapezoidalLeg::new(start, at([1e6 + 3e-10, 0.0, 0.0], 0.0), moving(3.0, 2.0)).unwrap();
    assert_eq!(none.duration(), 0.0);
    let micrometre = TrapezoidalLeg::new(start, at([1e6 + 1e-6, 0.0, 0.0], 0.0), moving(3.0, 2.0)).unwrap();
    for step in 0..=1000 {
        let sample = micrometre.sample(micrometre.duration() * f64::from(step) / 1000.0).unwrap();
        assert!(length(sample.acceleration) <= 2.0 * (1.0 + 1e-12), "{sample:?}");
        assert!(length(sample.velocity) <= 3.0 * (1.0 + 1e-12), "{sample:?}");
    }
}

#[test]
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let new = TrapezoidalLeg::new;
    let limits = moving(1.0, 1.0);
    let none = new(Pose::default(), east(2.0), Limits { max_speed: 0.0, ..limits }).unwrap_err();
    assert_eq!(none, Error::Limit { name: "max_speed", value: 0.0 });
    let negative = Limits { max_yaw_acceleration: -1.0, ..limits };
    let negative = new(Pose::default(), east(2.0), negative).unwrap_err();
    assert_eq!(negative, Error::Limit { name: "max_yaw_acceleration", value: -1.0 });
    let nan = new(Pose::default(), east(2.0), Limits { max_speed: f64::NAN, ..limits }).unwrap_err();
    assert!(matches!(nan, Error::Limit { name: "max_speed", value } if value.is_nan()), "{nan:?}");
    assert_eq!(
        new(Pose::default(), east(f64::MAX), Limits { max_speed: f64::MIN_POSITIVE, ..limits }).unwrap_err(),
        Error::NotFinite
    );
    let leg = new(Pose::default(), east(2.0), limits).unwrap();
    assert_eq!(leg.sample(-1.0).unwrap_err(), Error::OutsideLeg);
    assert_eq!(leg.sample(f64::NAN).unwrap_err(), Error::NotFinite);
}
