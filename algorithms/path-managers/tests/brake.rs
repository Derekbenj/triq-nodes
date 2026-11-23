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

#[test]
fn not_accelerating_it_is_flightstacks_brake() {
    // At 1.5 m/s, (1.2, -0.9), its velocity falls as 1 - 3u² + 2u³, whose rate 6u(1 - u) peaks at
    // 1.5 halfway: at 2 m/s² it takes 1.5 × 1.5 / 2 = 1.125 s, and goes on 1.5 × 1.125 / 2 m.
    let start = Trajectory { position: [1.0, 2.0, -3.0], velocity: [1.2, -0.9, 0.0], ..Trajectory::default() };
    let brake = Brake::quintic(&start, limits()).unwrap();
    close(brake.duration(), 1.125, 1e-12);
    for tenth in 0..=10 {
        let u = f64::from(tenth) / 10.0;
        let sample = brake.sample(u * 1.125).unwrap();
        let slowing = 1.0 - 3.0 * u * u + 2.0 * u * u * u;
        let along = 1.125 * (u - u * u * u + u.powi(4) / 2.0);
        for axis in 0..3 {
            close(sample.velocity[axis], start.velocity[axis] * slowing, 1e-12);
            close(sample.position[axis], start.position[axis] + start.velocity[axis] * along, 1e-12);
        }
    }
    close(length(brake.sample(1.125 / 2.0).unwrap().acceleration), 2.0, 1e-12);
    let finish = brake.finish();
    for axis in 0..3 {
        close(finish.position[axis], start.position[axis] + start.velocity[axis] * 1.125 / 2.0, 1e-12);
    }
    assert_eq!(brake.sample(1.125).unwrap(), Trajectory { position: finish.position, ..Trajectory::default() });
}

#[test]
fn accelerating_it_goes_on_as_it_was_and_its_velocity_is_the_cubic_from_its_start_to_rest() {
    // At 1 m/s north speeding up by 0.5 m/s², with 2 m/s²: the most |v₀|/T may be, k, is where
    // the acceleration's second peak (3k + m)²/(3(2k + m)) reaches 2, m = 0.5: k = (1.5 + √5)/3,
    // so T = 3/(1.5 + √5). Its velocity is the cubic from 1 m/s rising at 0.5 m/s² to rest,
    // (1 - u)²(1 + 2u) + 0.5 T u(1 - u)², and it ends v₀T/2 + a₀T²/12 on.
    let start = Trajectory { velocity: [1.0, 0.0, 0.0], acceleration: [0.5, 0.0, 0.0], ..Trajectory::default() };
    let brake = Brake::quintic(&start, limits()).unwrap();
    let duration = 3.0 / (1.5 + 5f64.sqrt());
    close(brake.duration(), duration, 1e-12);
    for tenth in 0..10 {
        let u = f64::from(tenth) / 10.0;
        let sample = brake.sample(u * duration).unwrap();
        let velocity = (1.0 - u).powi(2) * (1.0 + 2.0 * u) + 0.5 * duration * u * (1.0 - u).powi(2);
        let acceleration = (-6.0 * u * (1.0 - u)) / duration + 0.5 * (1.0 - u) * (1.0 - 3.0 * u);
        close(sample.velocity[0], velocity, 1e-12);
        close(sample.acceleration[0], acceleration, 1e-12);
    }
    close(brake.finish().position[0], duration / 2.0 + 0.5 * duration * duration / 12.0, 1e-12);
    assert!(sampled(&brake)[1] <= 2.0 * (1.0 + 1e-12));
}

#[test]
fn at_full_speed_still_speeding_up_it_passes_its_speed_limit_by_4_minus_2_root_2_and_no_more() {
    // At 3 m/s and 2 m/s² both north, T = (3/√2) × 3 / 2. Its speed (1 - u)²(1 + 2u) × 3 +
    // 2T u(1 - u)² peaks at u = 3 - 2√2, at (4 - 2√2) × 3 = 3.51 m/s. No smooth brake can do
    // without passing it: its speed is rising when it starts. Its acceleration never passes 2.
    let start = Trajectory { velocity: [3.0, 0.0, 0.0], acceleration: [2.0, 0.0, 0.0], ..Trajectory::default() };
    let brake = Brake::quintic(&start, limits()).unwrap();
    close(brake.duration(), 3.0 / 2f64.sqrt() * 3.0 / 2.0, 1e-12);
    let peak = brake.sample(brake.duration() * (3.0 - 2.0 * 2f64.sqrt())).unwrap();
    close(peak.velocity[0], (4.0 - 2.0 * 2f64.sqrt()) * 3.0, 1e-12);
    let [speed, acceleration, ..] = sampled(&brake);
    close(speed, (4.0 - 2.0 * 2f64.sqrt()) * 3.0, 1e-6);
    assert!(acceleration <= 2.0 * (1.0 + 1e-12));
}

#[test]
fn from_rest_but_speeding_up_it_takes_its_limits_own_time_shared_by_how_hard() {
    // No speed to time it by: T is |a₀|/a of the limits' own time 3/2 s, here 0.75 s. It goes on
    // a₀T²/12 = 0.046875 m, at no more than a₀T × 4/27 = 1/9 m/s, a third of the way through.
    let start = Trajectory { acceleration: [0.0, 1.0, 0.0], ..Trajectory::default() };
    let brake = Brake::quintic(&start, limits()).unwrap();
    close(brake.duration(), 0.75, 1e-12);
    close(brake.finish().position[1], 0.046875, 1e-12);
    close(brake.sample(0.25).unwrap().velocity[1], 1.0 / 9.0, 1e-12);
}

#[test]
fn its_turn_stops_in_its_own_time_not_in_the_time_its_motion_takes() {
    // Turning at 0.3 rad/s, its turn stops in 1.5 × 0.3 / 0.4 = 1.125 s, 0.3 × 1.125 / 2 rad on,
    // while at 3 m/s its motion takes 1.5 × 3 / 2 = 2.25 s.
    let start = Trajectory { velocity: [3.0, 0.0, 0.0], yaw: 1.0, yaw_rate: 0.3, ..Trajectory::default() };
    let brake = Brake::quintic(&start, limits()).unwrap();
    close(brake.duration(), 2.25, 1e-12);
    close(brake.finish().yaw, 1.0 + 0.3 * 1.125 / 2.0, 1e-12);
    let turned = brake.sample(1.125).unwrap();
    assert_eq!((turned.yaw_rate, turned.yaw_acceleration), (0.0, 0.0));
    close(turned.yaw, brake.finish().yaw, 1e-15);
    assert!(brake.sample(1.0).unwrap().velocity[0] > 0.0);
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
    let (near, far) = (Brake::quintic(&here, limits()).unwrap(), Brake::quintic(&there, limits()).unwrap());
    assert_eq!(near.duration(), far.duration());
    for axis in 0..3 {
        close(far.finish().position[axis] - there.position[axis], near.finish().position[axis], 1e-12);
    }
}

#[test]
fn still_it_takes_no_time_and_ends_where_it_is() {
    let still = Trajectory { position: [1.0, 2.0, -3.0], yaw: 0.7, ..Trajectory::default() };
    for brake in [Brake::quintic(&still, limits()), Brake::spline(&still, limits(), SplineLimits::default())] {
        let brake = brake.unwrap();
        assert_eq!(brake.duration(), 0.0);
        assert_eq!(brake.finish(), Pose { position: still.position, yaw: 0.7 });
        assert_eq!(brake.sample(0.0).unwrap(), still);
    }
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
fn a_spline_brake_at_every_limit_at_once_reaches_exactly_its_derived_bounds() {
    // Moving, accelerating, jerking and snapping north at every limit. It first brings its snap and
    // jerk to rest, a cubic in jerk from (20, 100) over (3/√2) × 20/100 s: snap stays within 100,
    // jerk peaks at (4 - 2√2) × 20, and acceleration rises by (3/(2√2) + 3/8) × 20²/100 = 5.74.
    // Then its acceleration, then its speed: each within every limit.
    let start = Trajectory {
        velocity: [3.0, 0.0, 0.0],
        acceleration: [2.0, 0.0, 0.0],
        jerk: [20.0, 0.0, 0.0],
        snap: [100.0, 0.0, 0.0],
        ..Trajectory::default()
    };
    let brake = Brake::spline(&start, limits(), SplineLimits::default()).unwrap();
    let (first, ball) = (3.0 / 2f64.sqrt() * 20.0 / 100.0, 3.0 / (2.0 * 2f64.sqrt()) + 3.0 / 8.0);
    // The jerk peaks a fraction 3 - 2√2 through the first step, and the acceleration at its end.
    close(brake.sample((3.0 - 2.0 * 2f64.sqrt()) * first).unwrap().jerk[0], (4.0 - 2.0 * 2f64.sqrt()) * 20.0, 1e-12);
    close(brake.sample(first).unwrap().acceleration[0], 2.0 + ball * 400.0 / 100.0, 1e-12);
    let [_, acceleration, jerk, snap, ..] = sampled(&brake);
    assert!(jerk <= (4.0 - 2.0 * 2f64.sqrt()) * 20.0 * (1.0 + 1e-12), "{jerk}");
    assert!(acceleration <= (2.0 + ball * 400.0 / 100.0) * (1.0 + 1e-12), "{acceleration}");
    assert!(snap <= 100.0 * (1.0 + 1e-12));
    let end = brake.sample(brake.duration()).unwrap();
    assert_eq!(end, Trajectory { position: brake.finish().position, ..Trajectory::default() });
}

#[test]
fn a_spline_brake_leaves_as_it_was_moving_through_snap_and_joins_its_stretches_through_snap() {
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
    for (actual, expected) in [
        (first.velocity, start.velocity),
        (first.acceleration, start.acceleration),
        (first.jerk, start.jerk),
        (first.snap, start.snap),
    ] {
        for axis in 0..3 {
            close(actual[axis], expected[axis], 1e-12 * (1.0 + expected[axis].abs()));
        }
    }
    close(first.yaw_rate, 0.1, 1e-15);
    close(first.yaw_acceleration, -0.05, 1e-15);
    // Nothing through snap jumps anywhere along it, where one stretch joins the next above all.
    // 8 µs apart, a velocity, an acceleration or a jerk within these limits moves less than
    // these, and a snap less than one: its rate, the crackle, is a few thousand at the most.
    let step = brake.duration() / 200_000.0;
    let mut previous = brake.sample(0.0).unwrap();
    for index in 1..=200_000 {
        let next = brake.sample(step * f64::from(index)).unwrap();
        for ((before, after), most) in [
            (previous.velocity, next.velocity),
            (previous.acceleration, next.acceleration),
            (previous.jerk, next.jerk),
            (previous.snap, next.snap),
        ]
        .into_iter()
        .zip([1e-3, 1e-3, 1e-2, 1.0])
        {
            let jump = length(std::array::from_fn(|axis| after[axis] - before[axis]));
            assert!(jump < most, "a jump of {jump} at {}", step * f64::from(index));
        }
        previous = next;
    }
}

#[test]
fn a_start_beyond_its_limits_or_not_finite_is_refused() {
    let spline = SplineLimits::default();
    for start in [
        Trajectory { velocity: [3.01, 0.0, 0.0], ..Trajectory::default() },
        Trajectory { acceleration: [0.0, 2.01, 0.0], ..Trajectory::default() },
        Trajectory { yaw_rate: -0.51, ..Trajectory::default() },
        Trajectory { yaw_acceleration: 0.41, ..Trajectory::default() },
    ] {
        assert_eq!(Brake::quintic(&start, limits()).unwrap_err(), Error::StartBeyondLimits);
        assert_eq!(Brake::spline(&start, limits(), spline).unwrap_err(), Error::StartBeyondLimits);
    }
    for start in [
        Trajectory { jerk: [20.01, 0.0, 0.0], ..Trajectory::default() },
        Trajectory { snap: [0.0, 0.0, 100.01], ..Trajectory::default() },
    ] {
        assert_eq!(Brake::spline(&start, limits(), spline).unwrap_err(), Error::StartBeyondLimits);
        // A quintic brake does not match a jerk or a snap, so neither is beyond it.
        assert!(Brake::quintic(&start, limits()).is_ok());
    }
    // A start at its limit but for rounding is within it.
    let rounded = Trajectory { velocity: [3.0 * (1.0 + 1e-15), 0.0, 0.0], ..Trajectory::default() };
    assert!(Brake::quintic(&rounded, limits()).is_ok() && Brake::spline(&rounded, limits(), spline).is_ok());
    let lost = Trajectory { velocity: [f64::NAN, 0.0, 0.0], ..Trajectory::default() };
    assert_eq!(Brake::quintic(&lost, limits()).unwrap_err(), Error::NotFinite);
    let lost = Trajectory { snap: [f64::INFINITY, 0.0, 0.0], ..Trajectory::default() };
    assert_eq!(Brake::spline(&lost, limits(), spline).unwrap_err(), Error::NotFinite);
    let slow = Limits { max_speed: 0.0, ..limits() };
    assert_eq!(
        Brake::quintic(&Trajectory::default(), slow).unwrap_err(),
        Error::Limit { name: "max_speed", value: 0.0 }
    );
    let brake = Brake::quintic(&Trajectory { velocity: [1.0, 0.0, 0.0], ..Trajectory::default() }, limits()).unwrap();
    assert_eq!(brake.sample(-1.0).unwrap_err(), Error::OutsideLeg);
}
