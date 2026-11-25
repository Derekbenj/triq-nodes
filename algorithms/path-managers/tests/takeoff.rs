//! A takeoff from where the vehicle stands. An estimate wanders while its vehicle stands on the
//! ground, by a barometer's walk and a receiver's slow error, and a leg that starts as gently as a
//! takeoff's climbs slower than that for its first seconds: measured from where the estimate was
//! when it began, the takeoff would be under its vehicle, which would stand until it came past.
//! So while the vehicle has not moved, its takeoff is moved to where the estimate has it: over
//! it, and raised to it wherever the leg is lower. What it is moved by is less as the leg goes on,
//! and nothing where the leg ends; once the vehicle moves, it is what it was then, but that a
//! vehicle that comes to rest again under way has its takeoff raised to it again.
//!
//! By default a path manager takes off to 2 m above the ground at 0.5 m/s, a quintic leg of
//! 1.875 × 2/0.5 = 7.5 s, and a vehicle slower than 0.1 m/s has not moved.
use triq_algorithm_path_managers::{Action, Route, RouteSettings};
use triq_message_types::{Mission, Motion, phases};

/// The time of the `n`-th estimate: sixteen a second.
fn at(n: u32) -> f64 {
    f64::from(n) / 16.0
}

/// A path manager told to fly to a waypoint 3 m up and 3 m north, and to hold there.
fn told_to_fly() -> Route {
    use triq_message_types::Waypoint;
    let mut route = Route::new(RouteSettings::default()).unwrap();
    let up = Waypoint { position: [3.0, 0.0, -3.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: true };
    route.hear(&[up], Mission { revision: 0, repeat: false }).unwrap();
    route
}

/// An estimate that has the vehicle at `position`, going at `velocity`, level and facing north.
fn estimate(time: f64, position: [f64; 3], velocity: [f64; 3]) -> Motion {
    Motion { time, position, velocity, ..Motion::ORIGIN }
}

/// How much of its 2 m the takeoff's leg has climbed `time` seconds in, and how fast that
/// changes: a quintic's 10u³ − 15u⁴ + 6u⁵ of its 7.5 s, and all of it after.
fn climbed(time: f64) -> (f64, f64) {
    let u = (time / 7.5).min(1.0);
    (u.powi(3) * (10.0 - 15.0 * u + 6.0 * u * u), 30.0 * u * u * (1.0 - u).powi(2) / 7.5)
}

/// Where the takeoff is and how it moves `time` seconds in, when it is moved by `off` where its
/// leg starts: the leg, from the origin to 2 m over it, and what is left of `off`.
fn moved_by(off: [f64; 3], time: f64) -> ([f64; 3], [f64; 3]) {
    let (done, rate) = climbed(time);
    let leg = [0.0, 0.0, -2.0];
    (
        std::array::from_fn(|axis| leg[axis] * done + off[axis] * (1.0 - done)),
        std::array::from_fn(|axis| (leg[axis] - off[axis]) * rate),
    )
}

fn near(actual: [f64; 3], expected: [f64; 3], what: &str) {
    let off = actual.iter().zip(expected).map(|(a, e)| (a - e).abs()).fold(0.0, f64::max);
    assert!(off < 1e-9, "{what}: {actual:?}, not {expected:?}");
}

/// Where a standing vehicle's estimate has wandered to by `time`: up at 0.1 m/s and north at
/// 0.05 m/s. The leg climbs slower than that until 2·rate = 0.1, 0.96 s in, and is under the
/// estimate until 2·done = 0.1·t, 1.45 s in.
fn wandered(time: f64) -> [f64; 3] {
    [0.05 * time, 0.0, -0.1 * time]
}

#[test]
fn while_the_vehicle_stands_its_takeoff_is_over_where_its_estimate_has_it_and_no_lower() {
    // The estimate says the vehicle is still, and has it further up and north at each step. The
    // takeoff is over the vehicle at every one. While the estimate rises faster than the leg, to
    // the estimate at 1 s, the takeoff is at the estimate's height, and rises as the leg does, so
    // the vehicle is asked to rise at once and for no place it is not at; after that the leg
    // rises faster, and the takeoff is above the vehicle. As it was planned, it would be under
    // the vehicle for 1.45 s, and 5 cm south of it after a second.
    let mut route = told_to_fly();
    for n in 0..=32 {
        let has = wandered(at(n));
        let (trajectory, navigation) = route.step(&estimate(at(n), has, [0.0; 3])).unwrap().expect("it sends");
        assert_eq!(navigation.phase, phases::TAKING_OFF);
        near([trajectory.position[0], trajectory.position[1], 0.0], [has[0], has[1], 0.0], "over the vehicle");
        if n <= 16 {
            near(trajectory.position, has, "where the estimate has it");
        } else {
            assert!(trajectory.position[2] < has[2], "at {} s it is under the estimate", at(n));
        }
        assert!(n == 0 || trajectory.velocity[2] < 0.0, "at {} s it does not rise", at(n));
    }
}

#[test]
fn once_the_vehicle_moves_its_takeoff_goes_on_from_there_and_ends_where_it_was_going() {
    // Still for half a second, its estimate wandering, and then rising at 0.2 m/s: the takeoff
    // stays moved by what it was when the vehicle last stood, whatever the estimate says after,
    // less and less of it as the leg goes on, and at the leg's end, 7.5 s from its start, it is
    // 2 m over where it began, and holds there. An estimate that says 0.09 m/s is of a vehicle
    // that stands, and 0.1 m/s of one that moves.
    let mut route = told_to_fly();
    // Moved to the estimate as it stood last, 0.5 s in: by where that was, over what was left of
    // the climb, less the leg's own.
    let (stood, (done, _)) = (wandered(at(8)), climbed(at(8)));
    let off = [stood[0] / (1.0 - done), 0.0, (stood[2] + 2.0 * done) / (1.0 - done)];
    for n in 0..=128 {
        let (has, velocity) = match n {
            0..=7 => (wandered(at(n)), [0.0; 3]),
            8 => (stood, [0.0, 0.0, -0.09]),
            9 => ([1.0, 1.0, -1.0], [0.0, 0.0, -0.1]),
            _ => ([1.0, -2.0, -0.5 * at(n)], [0.0, 0.0, -0.2]),
        };
        let (trajectory, navigation) = route.step(&estimate(at(n), has, velocity)).unwrap().expect("it sends");
        if n <= 8 {
            near(trajectory.position, has, "where the estimate has it");
        } else {
            let (position, velocity) = moved_by(off, at(n));
            near(trajectory.position, position, "where it is");
            near(trajectory.velocity, velocity, "how it moves");
        }
        if n >= 120 {
            assert_eq!(navigation.phase, phases::TAKEOFF_HOLDING, "at {} s", at(n));
            near(trajectory.position, [0.0, 0.0, -2.0], "where it holds");
        }
    }
}

#[test]
fn a_vehicle_that_follows_what_it_is_sent_or_never_moves_is_sent_the_leg_as_it_was_planned() {
    // The takeoff is only ever raised to the estimate, and by no more than the estimate is above
    // the leg. A vehicle that is where it was last sent is never above the leg, which has risen
    // since; nor is one that stays where it stood, whatever is sent. An estimate that reads lower
    // than the leg, as one that wanders down, leaves it where it is too.
    for follows in [true, false] {
        let mut route = told_to_fly();
        let mut has = [0.0; 3];
        for n in 0..=128 {
            let low = if follows { has } else { [0.0, 0.0, 0.02 * at(n)] };
            let (trajectory, _) = route.step(&estimate(at(n), low, [0.0; 3])).unwrap().expect("it sends");
            let (position, velocity) = moved_by([0.0; 3], at(n));
            near(trajectory.position, position, "where it is");
            near(trajectory.velocity, velocity, "how it moves");
            has = trajectory.position;
        }
    }
}

#[test]
fn a_takeoff_that_does_not_begin_from_a_standing_vehicle_is_as_it_is_planned() {
    // Told to hold a second into its takeoff, and then to fly: it takes off again from where it
    // was sending, in the air, and nothing of that follows the estimate, however still it says the
    // vehicle is and wherever it has it. Nor does a takeoff that begins from a vehicle that moves.
    let run = |wanders: bool| {
        let mut route = told_to_fly();
        let mut sent = Vec::new();
        for n in 0..=96 {
            match n {
                16 => route.set(RouteSettings { action: Action::Hold, ..RouteSettings::default() }).unwrap(),
                48 => route.set(RouteSettings { action: Action::Fly, ..RouteSettings::default() }).unwrap(),
                _ => {}
            }
            let has = if wanders { wandered(at(n)) } else { [0.0; 3] };
            sent.push(route.step(&estimate(at(n), has, [0.0, 0.0, -0.2])).unwrap().expect("it sends"));
        }
        sent
    };
    let (still, wandering) = (run(false), run(true));
    assert!(still[60..].iter().any(|(_, navigation)| navigation.phase == phases::TAKING_OFF));
    for (n, ((expected, _), (trajectory, _))) in still.iter().zip(&wandering).enumerate().skip(1) {
        let from = wandered(0.0);
        let moved: [f64; 3] = std::array::from_fn(|axis| trajectory.position[axis] - from[axis]);
        near(moved, expected.position, &format!("at the {n}th estimate"));
    }
}

#[test]
fn a_vehicle_that_comes_to_rest_again_has_its_takeoff_raised_to_it_again_and_no_more() {
    // It stands half a second, lifts at 0.2 m/s for half a second, and is then still again, its
    // estimate 0.3 m above the leg and a metre north of it: as one that left the ground and whose
    // estimate then wandered up past a leg that has hardly begun to climb, which would be asked
    // for less than its weight and set down again. The takeoff is raised to it, and from then
    // rises as the leg does. It stays over where the vehicle stood when it first moved: only a
    // vehicle that has never moved is where its takeoff is over. An estimate under the takeoff
    // lowers nothing.
    let mut route = told_to_fly();
    let stood = wandered(at(8));
    let (done, _) = climbed(at(8));
    let over = stood[0] / (1.0 - done);
    let mut raised = 0.0;
    for n in 0..=48 {
        let (leg, _) = moved_by([0.0; 3], at(n));
        let (has, velocity) = match n {
            0..=8 => (wandered(at(n)), [0.0; 3]),
            9..=16 => ([stood[0], 0.0, stood[2] - 0.2 * (at(n) - at(8))], [0.0, 0.0, -0.2]),
            17..=32 => ([1.0, 0.0, leg[2] - 0.3], [0.0; 3]),
            _ => ([1.0, 0.0, leg[2] + 0.5], [0.0; 3]),
        };
        let (trajectory, _) = route.step(&estimate(at(n), has, velocity)).unwrap().expect("it sends");
        let (done, _) = climbed(at(n));
        if (17..=32).contains(&n) {
            assert!((trajectory.position[2] - has[2]).abs() < 1e-9, "at {} s it is not at the estimate", at(n));
            raised = (trajectory.position[2] - leg[2]) / (1.0 - done);
        }
        if n > 32 {
            // What it was raised by where the leg starts is what it was when the vehicle was last
            // above it, and less of it is left as the leg goes on.
            let expected = leg[2] + raised * (1.0 - done);
            assert!((trajectory.position[2] - expected).abs() < 1e-9, "at {} s it was lowered", at(n));
        }
        if n > 8 {
            let north = over * (1.0 - done);
            assert!(
                (trajectory.position[0] - north).abs() < 1e-9,
                "at {} s it is {} north",
                at(n),
                trajectory.position[0]
            );
        }
    }
    assert!(raised < -0.3, "it was raised by {raised} m where the leg starts");
}
