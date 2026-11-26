//! Heights from where the vehicle starts. An estimate's height is off by metres where a vehicle
//! starts, as its receiver's altitude is, and moves far less than that in a flight. Told how high
//! the vehicle is when it first hears of it, standing on the ground or hanging in the air, a path
//! manager takes the estimate's height to be off by a constant, what makes it that high there, and
//! measures every height from there.
//!
//! By default a path manager takes off to 2 m above the ground at 0.5 m/s, flies no lower than
//! 0.5 m, and lands to 0.5 m below the ground.
use serde_json::json;
use triq_algorithm_path_managers::{Action, Route, RouteSettings};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

/// A vehicle whose estimate of down reads `bias` more than its own: a bias of −11 says it is 11 m
/// higher than it is. As its follower drives its estimate onto what it is sent, it is `bias` above
/// that, but never below the ground, at down 0.
struct Vehicle {
    position: [f64; 3],
    velocity: [f64; 3],
    bias: f64,
}

impl Vehicle {
    fn at(position: [f64; 3], bias: f64) -> Self {
        Self { position, velocity: [0.0; 3], bias }
    }

    fn estimate(&self, time: f64) -> Motion {
        let [north, east, down] = self.position;
        Motion { time, position: [north, east, down + self.bias], velocity: self.velocity, ..Motion::ORIGIN }
    }

    fn follow(&mut self, trajectory: &Trajectory) {
        let ([north, east, down], [ahead, aside, sinking]) = (trajectory.position, trajectory.velocity);
        let down = down - self.bias;
        (self.position, self.velocity) = if down >= 0.0 {
            ([north, east, 0.0], [ahead, aside, 0.0])
        } else {
            ([north, east, down], [ahead, aside, sinking])
        };
    }
}

/// The time of the `n`-th estimate: sixteen a second.
fn at(n: u32) -> f64 {
    f64::from(n) / 16.0
}

fn waypoint(position: [f64; 3]) -> Waypoint {
    Waypoint { position, yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: true }
}

fn settings(start_height: Option<f64>) -> RouteSettings {
    RouteSettings { start_height, ..RouteSettings::default() }
}

/// Settings of a path manager told that its vehicle stands on the ground, which lets go of what
/// it learns there over `memory` seconds.
fn forgetting(memory: f64) -> RouteSettings {
    RouteSettings { start_memory: Some(memory), ..settings(Some(0.0)) }
}

/// A flight from the ground at the origin to a waypoint 3 m up and 3 m north, told to land once it
/// holds there, on an estimate whose height reads `bias` low, by a path manager told `start_height`:
/// what it sent for each estimate, to 60 s, and where the vehicle was at the end.
fn flown(start_height: Option<f64>, bias: f64) -> (Vec<(Trajectory, Navigation)>, [f64; 3]) {
    let mut route = Route::new(settings(start_height)).unwrap();
    route.hear(&[waypoint([3.0, 0.0, -3.0])], Mission { revision: 0, repeat: false }).unwrap();
    let mut vehicle = Vehicle::at([0.0; 3], bias);
    let (mut sent, mut told) = (Vec::new(), false);
    for n in 0..960 {
        let (trajectory, navigation) = route.step(&vehicle.estimate(at(n))).unwrap().expect("it sends");
        if navigation.phase == phases::HOLDING && !told {
            told = true;
            route.set(RouteSettings { action: Action::Land, ..settings(start_height) }).unwrap();
        }
        vehicle.follow(&trajectory);
        sent.push((trajectory, navigation));
    }
    (sent, vehicle.position)
}

/// The phases a flight went through, in order.
fn phases_of(sent: &[(Trajectory, Navigation)]) -> Vec<u32> {
    let mut seen: Vec<u32> = sent.iter().map(|(_, navigation)| navigation.phase).collect();
    seen.dedup();
    seen
}

const WHOLE_FLIGHT: [u32; 6] =
    [phases::TAKING_OFF, phases::TAKEOFF_HOLDING, phases::FLYING, phases::HOLDING, phases::LANDING, phases::LANDED];

#[test]
fn told_it_stands_on_the_ground_it_flies_the_same_flight_however_far_off_its_estimates_height_is() {
    // With an estimate that is the truth, and told nothing: it takes off to 2 m, flies to 3 m up,
    // lands and says so, the vehicle on the ground. Told that it stands on the ground where it
    // starts, it does the same on an estimate that reads 11 m high or 7.5 m low: every place it
    // sends is the same place by that much, so that the vehicle is where it was in the exact
    // flight, and what it says it is doing is the same at every estimate.
    let (exact, landed) = flown(None, 0.0);
    assert_eq!(phases_of(&exact), WHOLE_FLIGHT);
    assert_eq!(landed, [3.0, 0.0, 0.0]);
    for bias in [-11.0, 7.5] {
        let (told, landed_at) = flown(Some(0.0), bias);
        assert_eq!(landed_at, landed, "read {bias} m low");
        for (n, ((expected, doing), (trajectory, navigation))) in exact.iter().zip(&told).enumerate() {
            assert_eq!((navigation.phase, navigation.waypoint), (doing.phase, doing.waypoint), "at estimate {n}");
            let [north, east, down] = expected.position;
            let off = trajectory.position.iter().zip([north, east, down + bias]).map(|(a, e)| (a - e).abs());
            assert!(off.fold(0.0, f64::max) < 1e-9, "at estimate {n}: {:?}", trajectory.position);
            let faster = trajectory.velocity.iter().zip(expected.velocity).map(|(a, e)| (a - e).abs());
            assert!(faster.fold(0.0, f64::max) < 1e-9, "at estimate {n}: {:?}", trajectory.velocity);
            assert_eq!(trajectory.landed, expected.landed, "at estimate {n}");
        }
    }
}

#[test]
fn told_nothing_an_estimate_that_reads_11_m_high_is_taken_for_a_vehicle_in_the_air() {
    // It takes the estimate's height as it is: 11 m up is above the 2 m it takes off to, so it
    // sets off for its waypoint, 3 m up, with no takeoff, and sends the vehicle, which stands on
    // the ground, 8 m down. Read 7.5 m low, it flies its 3 m at 10.5 m, and has landed 7 m above
    // the ground.
    let (high, on_the_ground) = flown(None, -11.0);
    assert_eq!(phases_of(&high)[0], phases::FLYING);
    assert!(!phases_of(&high).contains(&phases::TAKING_OFF));
    assert_eq!(on_the_ground[2], 0.0);
    let (low, landed) = flown(None, 7.5);
    let highest = low.iter().map(|(trajectory, _)| 7.5 - trajectory.position[2]).fold(0.0, f64::max);
    assert!((highest - 10.5).abs() < 1e-9, "it climbed to {highest} m");
    assert!((landed[2] + 7.0).abs() < 1e-9, "it landed at {landed:?}");
}

#[test]
fn told_it_hangs_20_m_up_it_is_in_the_air_and_flies_from_there() {
    // A vehicle put 20 m up, as one moved there by hand in a physics world, on an estimate that
    // reads 11 m high: 31 m. Told it is 20 m up, the path manager has it 20 m above the ground,
    // higher than it takes off to, and flies it to its waypoint 5 m north at 20 m, which by its
    // estimate is 31 m. Told it stands on the ground, as one made there is, it would take off.
    let fly = |start_height: Option<f64>| {
        let mut route = Route::new(settings(start_height)).unwrap();
        route.hear(&[waypoint([5.0, 0.0, -20.0])], Mission { revision: 0, repeat: false }).unwrap();
        let mut vehicle = Vehicle::at([0.0, 0.0, -20.0], -11.0);
        let mut sent = Vec::new();
        for n in 0..320 {
            let (trajectory, navigation) = route.step(&vehicle.estimate(at(n))).unwrap().expect("it sends");
            vehicle.follow(&trajectory);
            sent.push((trajectory, navigation));
        }
        (sent, vehicle.position)
    };
    let (sent, ends) = fly(Some(20.0));
    assert_eq!(phases_of(&sent), [phases::FLYING, phases::HOLDING]);
    assert_eq!(sent[0].0.position, [0.0, 0.0, -31.0]);
    assert!((sent[sent.len() - 1].0.position[2] + 31.0).abs() < 1e-9, "{:?}", sent[sent.len() - 1].0.position);
    assert!(ends.iter().zip([5.0, 0.0, -20.0]).all(|(at, to)| (at - to).abs() < 1e-9), "{ends:?}");
    let (standing, _) = fly(Some(0.0));
    assert_eq!(phases_of(&standing)[0], phases::TAKING_OFF);
}

#[test]
fn it_learns_where_it_starts_once_and_again_only_when_it_is_told_anew() {
    // Standing on an estimate that reads 11 m high, it flies to its waypoint 3 m up, 14 m by its
    // estimate, and stays. What the estimate says after does not move that: a vehicle its estimate
    // has 6 m higher is 6 m higher. Nor do new settings that say the same of where it started. Told
    // that it is now 8 m up, where its estimate has it 20 m up, it takes the estimate to read 12 m
    // high from the next estimate on; and told nothing of it any more, to be the truth.
    let mut route = Route::new(settings(Some(0.0))).unwrap();
    route.hear(&[waypoint([3.0, 0.0, -3.0])], Mission { revision: 0, repeat: false }).unwrap();
    let mut vehicle = Vehicle::at([0.0; 3], -11.0);
    let mut n = 0;
    let mut stays = |route: &mut Route, estimate: Option<Motion>, vehicle: &mut Vehicle| {
        n += 1;
        let estimate = estimate.map_or(vehicle.estimate(at(n)), |estimate| Motion { time: at(n), ..estimate });
        let (trajectory, navigation) = route.step(&estimate).unwrap().expect("it sends");
        vehicle.follow(&trajectory);
        (trajectory.position[2], navigation.phase)
    };
    while stays(&mut route, None, &mut vehicle).1 != phases::HOLDING {}
    assert_eq!(stays(&mut route, None, &mut vehicle).0, -14.0);
    let higher = Motion { position: [3.0, 0.0, -20.0], ..Motion::ORIGIN };
    assert_eq!(stays(&mut route, Some(higher), &mut vehicle).0, -14.0);
    route.set(RouteSettings { takeoff_hold_seconds: 2.0, ..settings(Some(0.0)) }).unwrap();
    assert_eq!(stays(&mut route, Some(higher), &mut vehicle).0, -14.0);
    route.set(settings(Some(8.0))).unwrap();
    assert_eq!(stays(&mut route, Some(higher), &mut vehicle).0, -15.0);
    assert_eq!(stays(&mut route, None, &mut vehicle).0, -15.0);
    route.set(settings(None)).unwrap();
    assert_eq!(stays(&mut route, None, &mut vehicle).0, -3.0);
}

#[test]
fn a_world_that_starts_again_is_learned_again() {
    // An estimate a second or more older than the last is of another world: the route starts again,
    // silent, and takes where that world's first estimate has the vehicle for where it starts.
    let mut route = Route::new(settings(Some(0.0))).unwrap();
    let mission = Mission { revision: 0, repeat: false };
    route.hear(&[waypoint([3.0, 0.0, -3.0])], mission).unwrap();
    let first = route.step(&Vehicle::at([0.0; 3], -11.0).estimate(100.0)).unwrap().expect("it sends");
    assert_eq!(first.0.position[2], -11.0);
    assert!(route.step(&Vehicle::at([0.0; 3], 4.0).estimate(1.0)).unwrap().is_none());
    route.hear(&[waypoint([3.0, 0.0, -3.0])], mission).unwrap();
    let again = route.step(&Vehicle::at([0.0; 3], 4.0).estimate(1.5)).unwrap().expect("it sends");
    assert_eq!((again.0.position[2], again.1.phase), (4.0, phases::TAKING_OFF));
}

#[test]
fn where_it_starts_is_a_height_of_none_or_more_or_not_given() {
    assert_eq!(RouteSettings::default().start_height, None);
    let given: RouteSettings = serde_json::from_value(json!({ "start_height": 20 })).unwrap();
    assert_eq!(given.start_height, Some(20.0));
    let not: RouteSettings = serde_json::from_value(json!({ "start_height": null })).unwrap();
    assert_eq!(not.start_height, None);
    for under in [-0.1, f64::NAN, f64::INFINITY] {
        let refused = Route::new(settings(Some(under))).unwrap_err();
        assert!(refused.contains("start_height"), "{refused}");
    }
    assert!(Route::new(settings(Some(0.0))).is_ok());
}

#[test]
fn what_it_learned_where_it_started_is_let_go_of_over_its_memory() {
    // What an estimate's height is off by wanders: what it was where the vehicle started says
    // less of it as time goes on. Told how long that takes, a thousand seconds, the path manager
    // takes each estimate's height to be off by what the first was, less all but e^(−t/1000) of
    // it t seconds on. Standing where an estimate reads 11 m high, it flies to its waypoint 3 m
    // up and stays: 20 s on that is 3 + 11·e^(−0.02) = 13.782 m by its estimate, and 50 s on
    // 13.464 m, where one that keeps what it learned stays at 14 m. What it sends stays at rest.
    let fly = |settings: RouteSettings| {
        let mut route = Route::new(settings).unwrap();
        route.hear(&[waypoint([3.0, 0.0, -3.0])], Mission { revision: 0, repeat: false }).unwrap();
        let mut vehicle = Vehicle::at([0.0; 3], -11.0);
        let mut sent = Vec::new();
        for n in 0..=800 {
            let (trajectory, navigation) = route.step(&vehicle.estimate(at(n))).unwrap().expect("it sends");
            vehicle.follow(&trajectory);
            sent.push((trajectory, navigation));
        }
        sent
    };
    let (kept, let_go) = (fly(settings(Some(0.0))), fly(forgetting(1000.0)));
    for n in [320, 800] {
        let (held, navigation) = let_go[n];
        assert_eq!(navigation.phase, phases::HOLDING);
        let expected = -3.0 - 11.0 * (-at(n as u32) / 1000.0).exp();
        assert!((held.position[2] - expected).abs() < 1e-9, "at {} s it sends {}", at(n as u32), held.position[2]);
        assert_eq!((held.velocity, kept[n].0.position[2]), ([0.0; 3], -14.0));
    }
    assert!((let_go[320].0.position[2] + 13.782).abs() < 1e-3 && (let_go[800].0.position[2] + 13.464).abs() < 1e-3);
    // At the first estimate nothing is let go of yet: it starts where the estimate has it.
    assert_eq!(let_go[0].0.position[2], -11.0);
}

#[test]
fn told_anew_how_high_it_is_it_remembers_from_then() {
    // Standing on an estimate that reads 11 m high, with a memory of 100 s, it flies to its
    // waypoint 3 m up and stays: t seconds on it sends 3 + 11·e^(−t/100) m up. Told then that it
    // is 8 m up, where its estimate has it 20 m up, it takes the estimate to read 12 m high from
    // the next estimate, and sends 15 m up; and ten seconds after that 3 + 12·e^(−0.1) = 13.858 m.
    let mut route = Route::new(forgetting(100.0)).unwrap();
    route.hear(&[waypoint([3.0, 0.0, -3.0])], Mission { revision: 0, repeat: false }).unwrap();
    let mut vehicle = Vehicle::at([0.0; 3], -11.0);
    let mut n = 0;
    loop {
        let (trajectory, navigation) = route.step(&vehicle.estimate(at(n))).unwrap().expect("it sends");
        vehicle.follow(&trajectory);
        if navigation.phase == phases::HOLDING {
            let expected = -3.0 - 11.0 * (-at(n) / 100.0).exp();
            assert!(
                (trajectory.position[2] - expected).abs() < 1e-9,
                "at {} s it sends {:?}",
                at(n),
                trajectory.position
            );
            break;
        }
        n += 1;
    }
    route.set(RouteSettings { start_height: Some(8.0), ..forgetting(100.0) }).unwrap();
    let higher = |n: u32| Motion { time: at(n), position: [3.0, 0.0, -20.0], ..Motion::ORIGIN };
    let sent = |route: &mut Route, n: u32| route.step(&higher(n)).unwrap().expect("it sends").0.position[2];
    let told = sent(&mut route, n + 1);
    assert!((told + 15.0).abs() < 1e-9, "{told}");
    let later = sent(&mut route, n + 161);
    assert!((later + 3.0 + 12.0 * (-0.1f64).exp()).abs() < 1e-9 && (later + 13.858).abs() < 1e-3, "{later}");
}

#[test]
fn its_memory_is_more_than_no_time_or_not_given() {
    assert_eq!(RouteSettings::default().start_memory, None);
    let given: RouteSettings = serde_json::from_value(json!({ "start_height": 0.1, "start_memory": 3000 })).unwrap();
    assert_eq!((given.start_height, given.start_memory), (Some(0.1), Some(3000.0)));
    for none in [0.0, -5.0, f64::NAN, f64::INFINITY] {
        let refused = Route::new(forgetting(none)).unwrap_err();
        assert!(refused.contains("start_memory"), "{refused}");
    }
}
