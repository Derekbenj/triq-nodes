//! A moving start brought to rest where it naturally stops, in a time that depends on how fast it
//! goes and turns, and on nothing it is to do next.
use triq_algorithm_path_managers::{Brake, Error, Limits, Pose, SplineLimits};
use triq_message_types::Trajectory;

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!((actual - expected).abs() <= tolerance, "{actual} is not {expected}");
}

fn limits() -> Limits {
    Limits { max_speed: 3.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 0.4 }
}

/// The largest of each over 20 001 samples: speed, acceleration, jerk, snap, yaw rate, yaw acceleration.
fn sampled(brake: &Brake) -> [f64; 6] {
    let mut most = [0.0f64; 6];
    for step in 0..=20_000 {
        let s = brake.sample(brake.duration() * f64::from(step) / 20_000.0).unwrap();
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

/// The fraction of the way a velocity falling as 1 - 3u² + 2u³ has gone, u of the way through:
/// its integral, u - u³ + u⁴/2, which is 1/2 at the end.
fn cubic_gone(u: f64) -> f64 {
    u - u * u * u + u.powi(4) / 2.0
}

#[test]
fn from_a_velocity_it_slows_as_flightstacks_brake_and_goes_three_quarters_of_v_squared_over_a() {
    // At 1.5 m/s, (1.2, -0.9), its velocity falls as 1 - 3u² + 2u³, whose rate 6u(1 - u) peaks at
    // 1.5 halfway: at 2 m/s² it takes 1.5 × 1.5 / 2 = 1.125 s, and goes on 1.5 × 1.125 / 2 =
    // 0.84375 m, which is 0.75 v²/a.
    let start = Trajectory { position: [1.0, 2.0, -3.0], velocity: [1.2, -0.9, 0.0], ..Trajectory::default() };
    let brake = Brake::cubic(&start, limits()).unwrap();
    close(brake.duration(), 1.125, 1e-12);
    for tenth in 0..=10 {
        let u = f64::from(tenth) / 10.0;
        let sample = brake.sample(u * 1.125).unwrap();
        let slowing = 1.0 - 3.0 * u * u + 2.0 * u * u * u;
        for axis in 0..3 {
            close(sample.velocity[axis], start.velocity[axis] * slowing, 1e-12);
            close(sample.position[axis], start.position[axis] + start.velocity[axis] * 1.125 * cubic_gone(u), 1e-12);
        }
    }
    close(length(brake.sample(1.125 / 2.0).unwrap().acceleration), 2.0, 1e-12);
    let finish = brake.finish();
    for axis in 0..3 {
        close(finish.position[axis] - start.position[axis], start.velocity[axis] / 1.5 * 0.75 * 1.5 * 1.5 / 2.0, 1e-12);
    }
    assert_eq!(brake.sample(1.125).unwrap(), Trajectory { position: finish.position, ..Trajectory::default() });
    let [speed, acceleration, ..] = sampled(&brake);
    assert!(speed <= 1.5 && acceleration <= 2.0 * (1.0 + 1e-12));
}

#[test]
fn its_acceleration_jumps_at_the_hand_over_so_that_it_never_runs_backward() {
    // At 0.1 m/s still slowing at 2 m/s², as a leg near its end is: matching that acceleration
    // would bring it to rest behind where it started. From its velocity alone it takes
    // 1.5 × 0.1 / 2 = 0.075 s and goes on 0.75 × 0.1² / 2 = 3.75 mm; its acceleration jumps from
    // -2 to 0, by no more than its limit.
    let start = Trajectory { velocity: [0.1, 0.0, 0.0], acceleration: [-2.0, 0.0, 0.0], ..Trajectory::default() };
    let brake = Brake::cubic(&start, limits()).unwrap();
    close(brake.duration(), 0.075, 1e-15);
    close(brake.finish().position[0], 0.00375, 1e-15);
    assert_eq!(brake.sample(0.0).unwrap().acceleration, [0.0; 3]);
    for step in 0..=1000 {
        let sample = brake.sample(0.075 * f64::from(step) / 1000.0).unwrap();
        assert!(sample.velocity[0] >= 0.0 && sample.velocity[0] <= 0.1 && sample.position[0] >= 0.0, "{sample:?}");
    }
}

#[test]
fn its_turn_stops_in_its_own_time_from_its_yaw_rate_alone() {
    // Turning at 0.3 rad/s, its turn stops in 1.5 × 0.3 / 0.4 = 1.125 s, 0.75 × 0.3² / 0.4 rad on,
    // while at 3 m/s its motion takes 1.5 × 3 / 2 = 2.25 s. Its yaw acceleration jumps to zero.
    let start = Trajectory {
        velocity: [3.0, 0.0, 0.0],
        yaw: 1.0,
        yaw_rate: 0.3,
        yaw_acceleration: -0.4,
        ..Trajectory::default()
    };
    let brake = Brake::cubic(&start, limits()).unwrap();
    close(brake.duration(), 2.25, 1e-12);
    close(brake.finish().yaw, 1.0 + 0.75 * 0.09 / 0.4, 1e-12);
    assert_eq!(brake.sample(0.0).unwrap().yaw_acceleration, 0.0);
    let turned = brake.sample(1.125).unwrap();
    assert_eq!((turned.yaw_rate, turned.yaw_acceleration, turned.yaw), (0.0, 0.0, brake.finish().yaw));
    assert!(brake.sample(1.125).unwrap().velocity[0] > 0.0);
    let mut previous = 1.0;
    for step in 0..=1000 {
        let sample = brake.sample(1.125 * f64::from(step) / 1000.0).unwrap();
        assert!(
            sample.yaw >= previous && sample.yaw_rate >= 0.0 && sample.yaw_acceleration.abs() <= 0.4 * (1.0 + 1e-12)
        );
        previous = sample.yaw;
    }
}

#[test]
fn where_it_is_going_next_changes_nothing_since_it_is_not_told() {
    // The same motion at two places brakes for the same time over the same distance.
    let here = Trajectory { velocity: [0.5, 1.0, -0.2], acceleration: [0.1, 0.3, 0.0], ..Trajectory::default() };
    let there = Trajectory { position: [100.0, -40.0, -7.0], yaw: 2.0, ..here };
    for (near, far) in [
        (Brake::cubic(&here, limits()), Brake::cubic(&there, limits())),
        (
            Brake::spline(&here, limits(), SplineLimits::default()),
            Brake::spline(&there, limits(), SplineLimits::default()),
        ),
    ] {
        let (near, far) = (near.unwrap(), far.unwrap());
        assert_eq!(near.duration(), far.duration());
        for axis in 0..3 {
            close(far.finish().position[axis] - there.position[axis], near.finish().position[axis], 1e-12);
        }
    }
}

#[test]
fn still_it_takes_no_time_and_ends_where_it_is() {
    let still = Trajectory { position: [1.0, 2.0, -3.0], yaw: 0.7, ..Trajectory::default() };
    for brake in [Brake::cubic(&still, limits()), Brake::spline(&still, limits(), SplineLimits::default())] {
        let brake = brake.unwrap();
        assert_eq!(brake.duration(), 0.0);
        assert_eq!(brake.finish(), Pose { position: still.position, yaw: 0.7 });
        assert_eq!(brake.sample(0.0).unwrap(), still);
    }
}

#[test]
fn a_rate_too_small_to_time_is_none_and_makes_no_number_that_is_not() {
    // Once, a yaw rate of 1e-310 rad/s braked in a subnormal time to a yaw acceleration of NaN.
    // A vector's length squares it, so 1e-150, whose square is an ordinary number, tries the floor.
    let barely = Trajectory {
        velocity: [1e-150, 0.0, 0.0],
        acceleration: [0.0, 1e-150, 0.0],
        yaw_rate: 1e-310,
        ..Trajectory::default()
    };
    for brake in [Brake::cubic(&barely, limits()), Brake::spline(&barely, limits(), SplineLimits::default())] {
        let brake = brake.unwrap();
        assert_eq!(brake.duration(), 0.0);
        let rest = brake.sample(0.0).unwrap();
        assert_eq!(rest, Trajectory::default());
    }
}

#[test]
fn a_start_beyond_its_limits_brakes_with_its_own_values_for_them() {
    // Faster, accelerating harder and turning faster than its limits allow, as after a gust or
    // in another brake: it is never refused. Its own speed, acceleration and yaw rate stand for
    // the limits it is beyond; every other limit holds.
    let start = Trajectory {
        velocity: [4.0, 0.0, 0.0],
        acceleration: [3.0, 0.0, 0.0],
        jerk: [0.0, 30.0, 0.0],
        snap: [0.0, 0.0, 150.0],
        yaw_rate: 0.6,
        ..Trajectory::default()
    };
    let spline = SplineLimits::default();
    let [speed, acceleration, ..] = sampled(&Brake::cubic(&start, limits()).unwrap());
    assert!(speed <= 4.0 && acceleration <= 2.0 * (1.0 + 1e-12), "{speed} {acceleration}");
    let brake = Brake::spline(&start, limits(), spline).unwrap();
    let [_, acceleration, jerk, snap, yaw_rate, yaw_acceleration] = sampled(&brake);
    assert!(acceleration <= 3.0 * (1.0 + 1e-12) && jerk <= 20.0 * (1.0 + 1e-12) && snap <= 100.0 * (1.0 + 1e-12));
    assert!(yaw_rate <= 0.6 && yaw_acceleration <= 0.4 * (1.0 + 1e-12));
}

#[test]
fn a_spline_brake_from_a_velocity_alone_is_flightstacks() {
    // Its velocity falls as 1 - S₇, S₇ = 35u⁴ - 84u⁵ + 70u⁶ - 20u⁷, whose rates peak at 35/16,
    // 84/(5√5) and 105/2: at 1.5 m/s, 2 m/s², 20 m/s³ and 100 m/s⁴ the first decides, 1.64 s.
    // It goes on vT(u - 7u⁵ + 14u⁶ - 10u⁷ + 2.5u⁸), the integral of 1 - S₇, and ends vT/2 on.
    let start = Trajectory { velocity: [0.0, 1.5, 0.0], ..Trajectory::default() };
    let brake = Brake::spline(&start, limits(), SplineLimits::default()).unwrap();
    let duration = 35.0 / 16.0 * 1.5 / 2.0;
    assert!(duration > (84.0 / (5.0 * 5f64.sqrt()) * 1.5 / 20.0).sqrt() && duration > (52.5 * 1.5 / 100.0f64).cbrt());
    close(brake.duration(), duration, 1e-12);
    for tenth in 0..=10 {
        let u = f64::from(tenth) / 10.0;
        let sample = brake.sample(u * duration).unwrap();
        let along = u - 7.0 * u.powi(5) + 14.0 * u.powi(6) - 10.0 * u.powi(7) + 2.5 * u.powi(8);
        let slowing = 1.0 - 35.0 * u.powi(4) + 84.0 * u.powi(5) - 70.0 * u.powi(6) + 20.0 * u.powi(7);
        close(sample.position[1], 1.5 * duration * along, 1e-12);
        close(sample.velocity[1], 1.5 * slowing, 1e-12);
    }
    close(brake.finish().position[1], 1.5 * duration / 2.0, 1e-12);
    let most = sampled(&brake);
    let allowed = [1.5, 2.0, 20.0, 100.0];
    for (most, allowed) in most.into_iter().zip(allowed) {
        assert!(most <= allowed * (1.0 + 1e-12), "{most} over {allowed}");
    }
}

#[test]
fn a_spline_brake_brings_its_acceleration_to_rest_then_its_velocity_ending_where_a_hand_sum_says() {
    // Moving at 1.2 m/s north and speeding up at 1.5 m/s² east, with 2 m/s², 20 m/s³ and
    // 100 m/s⁴. First its acceleration falls as 1 - S₅, S₅ the quintic smoothstep, whose rate and
    // acceleration peak at 15/8 and 10/√3: over T₁ = max(15/8 × 1.5 / 20, √(10/√3 × 1.5 / 100))
    // = 0.294 s. Its velocity gains 1.5 T₁ ∫(1 - S₅) = 1.5 T₁/2 east, and it goes on
    // 1.2 T₁ north and 1.5 T₁² × 5/14 east, ∫∫(1 - S₅) being 1/2 - 1/2 + 1/2 - 1/7. Then its
    // velocity falls as 1 - S₇ over T₂, going on half of it × T₂.
    let start = Trajectory {
        position: [1.0, 2.0, -3.0],
        velocity: [1.2, 0.0, 0.0],
        acceleration: [0.0, 1.5, 0.0],
        ..Trajectory::default()
    };
    let brake = Brake::spline(&start, limits(), SplineLimits::default()).unwrap();
    let first = (15.0 / 8.0 * 1.5 / 20.0f64).max((10.0 / 3f64.sqrt() * 1.5 / 100.0).sqrt());
    let joined = [start.position[0] + 1.2 * first, start.position[1] + 1.5 * first * first * 5.0 / 14.0, -3.0];
    let moving = [1.2, 1.5 * first / 2.0, 0.0];
    let speed = length(moving);
    let second = (35.0 / 16.0 * speed / 2.0)
        .max((84.0 / (5.0 * 5f64.sqrt()) * speed / 20.0).sqrt())
        .max((52.5 * speed / 100.0f64).cbrt());
    close(brake.duration(), first + second, 1e-12);
    let at_join = brake.sample(first).unwrap();
    for axis in 0..3 {
        close(at_join.position[axis], joined[axis], 1e-12);
        close(at_join.velocity[axis], moving[axis], 1e-12);
        close(brake.finish().position[axis], joined[axis] + moving[axis] * second / 2.0, 1e-12);
    }
    // Where its two stretches meet, nothing through snap moves by more than 2 µs of its rate.
    let (before, after) = (brake.sample(first - 1e-6).unwrap(), brake.sample(first + 1e-6).unwrap());
    for (before, after, most) in [
        (before.position, after.position, 2e-6 * 1.5),
        (before.velocity, after.velocity, 2e-6 * 2.0),
        (before.acceleration, after.acceleration, 2e-6 * 20.0),
        (before.jerk, after.jerk, 2e-6 * 100.0),
    ] {
        assert!(length(std::array::from_fn(|axis| after[axis] - before[axis])) <= most, "{before:?} {after:?}");
    }
    let end = brake.sample(brake.duration()).unwrap();
    assert_eq!(end, Trajectory { position: brake.finish().position, ..Trajectory::default() });
}

#[test]
fn a_spline_brake_hands_over_through_acceleration_its_jerk_and_snap_jumping() {
    let start = Trajectory {
        position: [1.0, -2.0, -3.0],
        velocity: [1.0, -0.5, 0.2],
        acceleration: [0.4, 0.3, -0.1],
        jerk: [-2.0, 5.0, 1.0],
        snap: [30.0, -10.0, 4.0],
        yaw: 0.2,
        yaw_rate: 0.1,
        yaw_acceleration: -0.05,
        ..Trajectory::default()
    };
    let brake = Brake::spline(&start, limits(), SplineLimits::default()).unwrap();
    let first = brake.sample(0.0).unwrap();
    assert_eq!((first.position, first.yaw), (start.position, start.yaw));
    for (actual, expected) in [(first.velocity, start.velocity), (first.acceleration, start.acceleration)] {
        for axis in 0..3 {
            close(actual[axis], expected[axis], 1e-12 * (1.0 + expected[axis].abs()));
        }
    }
    close(first.yaw_rate, 0.1, 1e-15);
    // Its jerk, snap and yaw acceleration start at rest: each jumps by the start's own.
    assert_eq!((first.jerk, first.snap, first.yaw_acceleration), ([0.0; 3], [0.0; 3], 0.0));
}

#[test]
fn a_spline_brake_from_every_limit_at_once_passes_its_speed_limit_by_what_its_acceleration_adds() {
    // At 3 m/s and 2 m/s² both north, with 20 m/s³ and 100 m/s⁴: its acceleration falls over
    // T₁ = max(15/8 × 2/20, √(10/√3 × 2/100)) = 0.340 s, which adds 2 × T₁/2 to its speed:
    // 3.34 m/s, the most it goes, and more than 3 only because its start was speeding up. Every
    // other limit holds.
    let start = Trajectory { velocity: [3.0, 0.0, 0.0], acceleration: [2.0, 0.0, 0.0], ..Trajectory::default() };
    let brake = Brake::spline(&start, limits(), SplineLimits::default()).unwrap();
    let first = (10.0 / 3f64.sqrt() * 2.0 / 100.0).sqrt();
    close(brake.sample(first).unwrap().velocity[0], 3.0 + first, 1e-12);
    let [speed, acceleration, jerk, snap, ..] = sampled(&brake);
    assert!(speed <= (3.0 + first) * (1.0 + 1e-12), "{speed}");
    assert!(acceleration <= 2.0 * (1.0 + 1e-12) && jerk <= 20.0 * (1.0 + 1e-12) && snap <= 100.0 * (1.0 + 1e-12));
}

#[test]
fn what_it_cannot_work_with_is_refused_and_says_why() {
    let spline = SplineLimits::default();
    let lost = Trajectory { velocity: [f64::NAN, 0.0, 0.0], ..Trajectory::default() };
    assert_eq!(Brake::cubic(&lost, limits()).unwrap_err(), Error::NotFinite);
    let lost = Trajectory { acceleration: [f64::INFINITY, 0.0, 0.0], ..Trajectory::default() };
    assert_eq!(Brake::spline(&lost, limits(), spline).unwrap_err(), Error::NotFinite);
    let lost = Trajectory { yaw_rate: f64::NAN, ..Trajectory::default() };
    assert_eq!(Brake::cubic(&lost, limits()).unwrap_err(), Error::NotFinite);
    let slow = Limits { max_acceleration: 0.0, ..limits() };
    assert_eq!(
        Brake::cubic(&Trajectory::default(), slow).unwrap_err(),
        Error::Limit { name: "max_acceleration", value: 0.0 }
    );
    let brake = Brake::cubic(&Trajectory { velocity: [1.0, 0.0, 0.0], ..Trajectory::default() }, limits()).unwrap();
    assert_eq!(brake.sample(-1.0).unwrap_err(), Error::OutsideLeg);
}
