//! The route a path manager flies, stepped by hand with estimates and missions: when it is
//! silent, what it sends at each moment by a timetable worked out from its legs, and what it
//! refuses.
//!
//! The limits are 1 m/s, 10 m/s², 10 rad/s and 100 rad/s², and it takes off and lands at 1 m/s
//! too. A quintic leg of L metres at v m/s then takes 1.875 L / v whenever L is more than a fifth
//! of a metre and it turns less than a few radians: its speed binds before its acceleration, as
//! √(10/√3 × L / 10) < 1.875 L / v for those, and before its yaw limits (see `QuinticLeg`).
//! Halfway through, it is halfway along, at 1.875 L / T. It takes off to 2 m above the ground,
//! whose down is 0, and lands to 0.5 m below it.
use triq_algorithm_path_managers::{Action, Error, Limits, Profile, Refusal, Route, RouteSettings};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

fn settings() -> RouteSettings {
    RouteSettings {
        limits: Limits { max_speed: 1.0, max_acceleration: 10.0, max_yaw_rate: 10.0, max_yaw_acceleration: 100.0 },
        takeoff_speed: 1.0,
        landing_speed: 1.0,
        ..RouteSettings::default()
    }
}

fn route() -> Route {
    Route::new(settings()).unwrap()
}

/// A vehicle at `position`, level, facing north and still.
fn still(time: f64, position: [f64; 3]) -> Motion {
    Motion { time, position, ..Motion::ORIGIN }
}

const GROUND: [f64; 3] = [0.0, 0.0, 0.0];

fn mission(revision: u64) -> Mission {
    Mission { revision, repeat: false }
}

fn waypoint(position: [f64; 3], speed: f64, hold_seconds: f64) -> Waypoint {
    Waypoint { position, yaw: 0.0, speed, hold_seconds, hold_forever: false }
}

/// What the route sends for an estimate at `time` of a vehicle at `position`: something.
fn sent(route: &mut Route, time: f64, position: [f64; 3]) -> (Trajectory, Navigation) {
    route.step(&still(time, position)).unwrap().unwrap_or_else(|| panic!("nothing was sent at {time}"))
}

fn close(actual: [f64; 3], expected: [f64; 3]) {
    let off = (0..3).map(|axis| (actual[axis] - expected[axis]).abs()).fold(0.0, f64::max);
    assert!(off <= 1e-12, "{actual:?} is not {expected:?}");
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() <= 1e-12, "{actual} is not {expected}");
}

#[test]
fn it_is_silent_before_its_first_mission() {
    let mut route = route();
    for time in [0.0, 0.5, 1.0] {
        assert_eq!(route.step(&still(time, GROUND)), Ok(None));
    }
    route.hear(&[waypoint([2.0, 0.0, -2.0], 1.0, 0.0)], mission(0)).unwrap();
    assert!(route.step(&still(1.5, GROUND)).unwrap().is_some());
}

/// Three waypoints at the height it takes off to: the second is 4 m on at half a metre a second,
/// turning 1 rad, and the third does not turn.
fn three() -> [Waypoint; 3] {
    [
        Waypoint { position: [2.0, 0.0, -2.0], yaw: 0.0, speed: 2.0, hold_seconds: 1.5, hold_forever: false },
        Waypoint { position: [2.0, 4.0, -2.0], yaw: 1.0, speed: 0.5, hold_seconds: 2.0, hold_forever: false },
        Waypoint { position: [0.0, 4.0, -2.0], yaw: 1.0, speed: 1.0, hold_seconds: 0.0, hold_forever: false },
    ]
}

#[test]
fn a_mission_heard_on_the_ground_takes_off_holds_and_flies_each_waypoint_by_its_timetable() {
    // It climbs 2 m in 3.75 s, holds a second, flies 2 m at min(1, 2) m/s in 3.75 s, holds 1.5 s,
    // flies 4 m at 0.5 m/s in 15 s, holds 2 s, flies 2 m in 3.75 s, and holds at the last for
    // ever. The vehicle stays on the ground all along: the reference goes on by time.
    let mut route = route();
    route.hear(&three(), mission(0)).unwrap();
    let (taking_off, holding, flying, held) =
        (phases::TAKING_OFF, phases::TAKEOFF_HOLDING, phases::FLYING, phases::HOLDING);
    let timetable = [
        (0.0, taking_off, -1),
        (3.7, taking_off, -1),
        (3.75, holding, -1),
        (4.7, holding, -1),
        (4.75, flying, 0),
        (8.4, flying, 0),
        (8.5, held, 0),
        (9.9, held, 0),
        (10.0, flying, 1),
        (24.9, flying, 1),
        (25.0, held, 1),
        (26.9, held, 1),
        (27.0, flying, 2),
        (30.7, flying, 2),
        (30.75, held, 2),
        (100.0, held, 2),
    ];
    for (time, phase, number) in timetable {
        let (trajectory, navigation) = sent(&mut route, time, GROUND);
        assert_eq!(navigation, Navigation { time, phase, waypoint: number }, "at {time}");
        assert_eq!(trajectory.time, time);
    }
}

#[test]
fn on_its_way_it_is_where_its_legs_put_it() {
    let mut route = route();
    route.hear(&three(), mission(0)).unwrap();
    let (start, _) = sent(&mut route, 0.0, GROUND);
    assert_eq!(start, Trajectory::default());
    // Halfway up, at 2 × 1.875 / 3.75 = 1 m/s upward.
    let (climbing, _) = sent(&mut route, 1.875, GROUND);
    close(climbing.position, [0.0, 0.0, -1.0]);
    close(climbing.velocity, [0.0, 0.0, -1.0]);
    let (up, _) = sent(&mut route, 4.0, GROUND);
    assert_eq!(up, Trajectory { time: 4.0, position: [0.0, 0.0, -2.0], ..Trajectory::default() });
    let (first, _) = sent(&mut route, 4.75 + 1.875, GROUND);
    close(first.position, [1.0, 0.0, -2.0]);
    close(first.velocity, [1.0, 0.0, 0.0]);
    // Halfway along the second, at 4 × 1.875 / 15 = 0.5 m/s, turning at 1 × 1.875 / 15 rad/s.
    let (second, _) = sent(&mut route, 17.5, GROUND);
    close(second.position, [2.0, 2.0, -2.0]);
    close(second.velocity, [0.0, 0.5, 0.0]);
    near(second.yaw, 0.5);
    near(second.yaw_rate, 0.125);
    let (arrived, _) = sent(&mut route, 26.0, GROUND);
    assert_eq!(arrived, Trajectory { time: 26.0, position: [2.0, 4.0, -2.0], yaw: 1.0, ..Trajectory::default() });
    let (last, _) = sent(&mut route, 50.0, GROUND);
    assert_eq!(last, Trajectory { time: 50.0, position: [0.0, 4.0, -2.0], yaw: 1.0, ..Trajectory::default() });
}

#[test]
fn a_mission_that_begins_below_the_takeoff_height_climbs_to_it_straight_up_and_one_above_flies() {
    // It takes off to 2 m above the ground, a down of -2. From below the ground, as an estimate
    // that reads low may be, from on it, from 0.19 m up and from 0.21 m up alike, it climbs there,
    // 1.875 s a metre, and holds; from that height or above, it flies.
    let first = waypoint([2.0, 0.0, -5.0], 1.0, 0.0);
    let heard = |settings: RouteSettings| {
        let mut route = Route::new(settings).unwrap();
        route.hear(&[first], mission(0)).unwrap();
        route
    };
    for down in [0.3, 0.0, -0.19, -0.21, -1.5] {
        let mut route = heard(settings());
        assert_eq!(sent(&mut route, 0.0, [1.0, 2.0, down]).1.phase, phases::TAKING_OFF, "from {down}");
        let (up, holding) = sent(&mut route, 1.875 * (2.0 + down) + 0.5, [1.0, 2.0, down]);
        assert_eq!((up.position, holding.phase), ([1.0, 2.0, -2.0], phases::TAKEOFF_HOLDING), "from {down}");
    }
    for down in [-2.0, -5.0] {
        let mut route = heard(settings());
        assert_eq!(
            sent(&mut route, 0.0, [1.0, 2.0, down]).1,
            Navigation { time: 0.0, phase: phases::FLYING, waypoint: 0 }
        );
    }
    // A raised ground raises it: 2 m above a ground at 1 m up is a down of -3.
    let mut raised = heard(RouteSettings { ground: -1.0, ..settings() });
    assert_eq!(sent(&mut raised, 0.0, [0.0, 0.0, -2.5]).1.phase, phases::TAKING_OFF);
    assert_eq!(sent(&mut raised, 1.5, [0.0, 0.0, -2.5]).0.position, [0.0, 0.0, -3.0]);
}

#[test]
fn its_takeoff_climbs_and_holds_as_its_settings_say() {
    // 4 m up at its takeoff speed of 0.5 m/s, less than the limits' 1, is 1.875 × 4 / 0.5 = 15 s,
    // halfway at 1.875 × 4 / 15 = 0.5 m/s; then 0.5 s held.
    let quick = RouteSettings { takeoff_height: 4.0, takeoff_speed: 0.5, takeoff_hold_seconds: 0.5, ..settings() };
    let mut route = Route::new(quick).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -4.0], 1.0, 0.0)], mission(0)).unwrap();
    assert_eq!(sent(&mut route, 0.0, GROUND).1.phase, phases::TAKING_OFF);
    let (halfway, _) = sent(&mut route, 7.5, GROUND);
    close(halfway.position, [0.0, 0.0, -2.0]);
    close(halfway.velocity, [0.0, 0.0, -0.5]);
    assert_eq!(sent(&mut route, 14.9, GROUND).1.phase, phases::TAKING_OFF);
    let (up, holding) = sent(&mut route, 15.0, GROUND);
    assert_eq!((up.position, holding.phase), ([0.0, 0.0, -4.0], phases::TAKEOFF_HOLDING));
    assert_eq!(sent(&mut route, 15.4, GROUND).1.phase, phases::TAKEOFF_HOLDING);
    // The first waypoint is where it took off to: its leg takes no time, and it holds there.
    assert_eq!(sent(&mut route, 15.5, GROUND).1, Navigation { time: 15.5, phase: phases::HOLDING, waypoint: 0 });
}

#[test]
fn a_mission_heard_in_the_air_flies_to_its_first_waypoint_at_once() {
    let mut route = route();
    route.hear(&three(), mission(0)).unwrap();
    let (start, navigation) = sent(&mut route, 2.0, [0.0, 0.0, -2.0]);
    assert_eq!(navigation, Navigation { time: 2.0, phase: phases::FLYING, waypoint: 0 });
    assert_eq!(start.position, [0.0, 0.0, -2.0]);
    assert_eq!(sent(&mut route, 5.75, [0.0, 0.0, -2.0]).1.phase, phases::HOLDING);
}

#[test]
fn a_moving_start_is_braked_first_and_its_leg_starts_where_the_brake_ends() {
    // At 1 m/s north, a quintic profile's brake takes 1.5 × 1 / 10 = 0.15 s and goes on
    // 0.75 × 1² / 10 = 0.075 m. The leg is then 2 m to the waypoint, 3.75 s. The brake is part of
    // the way to the waypoint, so it is flying all along.
    let mut route = route();
    route.hear(&[waypoint([2.075, 0.0, -5.0], 1.0, 0.0)], mission(0)).unwrap();
    let moving = Motion { time: 0.0, position: [0.0, 0.0, -5.0], velocity: [1.0, 0.0, 0.0], ..Motion::ORIGIN };
    let (start, navigation) = route.step(&moving).unwrap().unwrap();
    assert_eq!((start.position, start.velocity), ([0.0, 0.0, -5.0], [1.0, 0.0, 0.0]));
    assert_eq!(navigation.phase, phases::FLYING);
    let (stopped, _) = sent(&mut route, 0.15, [0.0, 0.0, -5.0]);
    close(stopped.position, [0.075, 0.0, -5.0]);
    close(stopped.velocity, [0.0; 3]);
    let (halfway, navigation) = sent(&mut route, 0.15 + 1.875, [0.0, 0.0, -5.0]);
    close(halfway.position, [1.075, 0.0, -5.0]);
    close(halfway.velocity, [1.0, 0.0, 0.0]);
    assert_eq!(navigation.phase, phases::FLYING);
    assert_eq!(sent(&mut route, 3.95, [0.0, 0.0, -5.0]).1.phase, phases::HOLDING);
}

#[test]
fn it_faces_where_the_vehicle_faces_when_it_starts() {
    // A quarter turn to the right, about down: facing east.
    let quarter = std::f64::consts::FRAC_PI_4;
    let east =
        Motion { position: [0.0, 0.0, -2.0], attitude: [0.0, 0.0, quarter.sin(), quarter.cos()], ..Motion::ORIGIN };
    let mut route = route();
    route
        .hear(&[Waypoint { yaw: std::f64::consts::FRAC_PI_2, ..waypoint([2.0, 0.0, -2.0], 1.0, 0.0) }], mission(0))
        .unwrap();
    let (start, _) = route.step(&east).unwrap().unwrap();
    near(start.yaw, std::f64::consts::FRAC_PI_2);
}

#[test]
fn it_holds_at_each_waypoint_for_its_time_and_at_the_last_in_the_air_for_ever() {
    let mut route = route();
    route.hear(&three(), mission(0)).unwrap();
    sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
    for time in [1000.0, 1e6] {
        let (trajectory, navigation) = sent(&mut route, time, [0.0, 0.0, -2.0]);
        assert_eq!(navigation, Navigation { time, phase: phases::HOLDING, waypoint: 2 });
        assert_eq!(trajectory.position, [0.0, 4.0, -2.0]);
    }
}

/// Two waypoints 2 m apart, a second's hold at each, flown from the first's place in the air.
fn there_and_back(repeat: bool) -> Route {
    let mut route = route();
    let pair = [waypoint([2.0, 0.0, -2.0], 1.0, 1.0), waypoint([0.0, 0.0, -2.0], 1.0, 1.0)];
    route.hear(&pair, Mission { revision: 0, repeat }).unwrap();
    route
}

#[test]
fn repeat_goes_to_the_first_again_after_the_last() {
    // 3.75 s each way and a second at each end: a lap of 9.5 s.
    let at = |route: &mut Route, time: f64| {
        let navigation = sent(route, time, [0.0, 0.0, -2.0]).1;
        (navigation.phase, navigation.waypoint)
    };
    let (flying, holding) = (phases::FLYING, phases::HOLDING);
    let mut route = there_and_back(true);
    for (time, expected) in [
        (0.0, (flying, 0)),
        (4.0, (holding, 0)),
        (5.0, (flying, 1)),
        (9.0, (holding, 1)),
        (9.5, (flying, 0)),
        (13.25, (holding, 0)),
        (14.25, (flying, 1)),
        (19.0, (flying, 0)),
    ] {
        assert_eq!(at(&mut route, time), expected, "at {time}");
    }
    let mut once = there_and_back(false);
    for (time, expected) in [(0.0, (flying, 0)), (9.0, (holding, 1)), (9.5, (holding, 1)), (19.0, (holding, 1))] {
        assert_eq!(at(&mut once, time), expected, "at {time}");
    }
}

#[test]
fn a_repeating_mission_of_one_waypoint_that_holds_stays_there() {
    let mut route = route();
    route.hear(&[waypoint([2.0, 0.0, -2.0], 1.0, 2.0)], Mission { revision: 0, repeat: true }).unwrap();
    sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
    for time in [3.75, 5.0, 6.0, 7.0, 7.75, 100.0] {
        let (trajectory, navigation) = sent(&mut route, time, [0.0, 0.0, -2.0]);
        assert_eq!(navigation, Navigation { time, phase: phases::HOLDING, waypoint: 0 }, "at {time}");
        assert_eq!(trajectory.position, [2.0, 0.0, -2.0]);
    }
}

#[test]
fn a_repeating_mission_that_goes_round_in_no_time_is_refused() {
    // Its waypoints all one place, facing one way, a whole turn being none, with no holds: going
    // round it would never end.
    let here = waypoint([2.0, 0.0, -2.0], 1.0, 0.0);
    let repeating = Mission { revision: 0, repeat: true };
    let turned = Waypoint { yaw: std::f64::consts::TAU, ..here };
    for waypoints in [vec![here], vec![here, here], vec![here, turned]] {
        assert_eq!(route().hear(&waypoints, repeating), Err(Refusal::NoTime), "{waypoints:?}");
    }
    // Once round, or round with a hold, a hold until told, or a leg, takes time.
    let held = Waypoint { hold_seconds: 0.5, ..here };
    let until_told = Waypoint { hold_forever: true, ..here };
    let elsewhere = waypoint([2.0, 0.0, -3.0], 1.0, 0.0);
    assert_eq!(route().hear(&[here, here], mission(0)), Ok(()));
    for waypoints in [[here, held], [here, until_told], [here, elsewhere]] {
        assert_eq!(route().hear(&waypoints, repeating), Ok(()), "{waypoints:?}");
    }
}

#[test]
fn a_waypoint_that_holds_for_ever_holds_until_told_to_go_on_each_time() {
    let forever = |position| Waypoint { hold_forever: true, ..waypoint(position, 1.0, 5.0) };
    let mut route = route();
    let waypoints = [forever([2.0, 0.0, -2.0]), forever([2.0, 2.0, -2.0]), waypoint([0.0, 2.0, -2.0], 1.0, 0.0)];
    route.hear(&waypoints, mission(0)).unwrap();
    sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
    for time in [3.75, 10.0, 100.0] {
        assert_eq!(sent(&mut route, time, GROUND).1, Navigation { time, phase: phases::HOLDING, waypoint: 0 });
    }
    // Being told to fly the mission is not being told to go on.
    route.set(RouteSettings { action: Action::Fly, ..settings() }).unwrap();
    assert_eq!(sent(&mut route, 101.0, GROUND).1.waypoint, 0);
    // Told at 101 s, the last time it sent: its leg to the next began then.
    let go_on = RouteSettings { action: Action::GoOn, ..settings() };
    route.set(go_on).unwrap();
    let (halfway, navigation) = sent(&mut route, 101.0 + 1.875, GROUND);
    assert_eq!(navigation.waypoint, 1);
    close(halfway.position, [2.0, 1.0, -2.0]);
    assert_eq!(sent(&mut route, 200.0, GROUND).1, Navigation { time: 200.0, phase: phases::HOLDING, waypoint: 1 });
    // Told again, with nothing else changed, it goes on again.
    route.set(go_on).unwrap();
    assert_eq!(sent(&mut route, 201.0, GROUND).1, Navigation { time: 201.0, phase: phases::FLYING, waypoint: 2 });
}

#[test]
fn landing_comes_down_below_the_ground_and_has_landed_once_the_vehicle_has_stopped() {
    // Held 2 m up, told to land at 1 s, it aims 0.5 m below the ground: 2.5 m down in 4.6875 s,
    // halfway at 3.34375 s. It reaches the ground at 0.8 of the way, between 4.125 s and 4.1875 s,
    // where s = 0.790 and 0.809. The vehicle is still from the start, 0.4 m up, no higher than the
    // landing's depth, so it has landed a second after that, at 5.1875 s. Then it says so, at rest
    // where it landed, for every estimate, until it is told to fly.
    let landing = || {
        let mut route = route();
        route.hear(&[waypoint([0.0, 0.0, -2.0], 1.0, 0.0)], mission(0)).unwrap();
        sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
        sent(&mut route, 1.0, [0.0, 0.0, -2.0]);
        route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
        route
    };
    let mut route = landing();
    let (halfway, navigation) = sent(&mut route, 3.34375, [0.0, 0.0, -0.4]);
    close(halfway.position, [0.0, 0.0, -0.75]);
    assert_eq!(navigation, Navigation { time: 3.34375, phase: phases::LANDING, waypoint: -1 });
    for n in 54..83 {
        let time = f64::from(n) / 16.0;
        assert_eq!(sent(&mut route, time, [0.0, 0.0, -0.4]).1.phase, phases::LANDING, "at {time}");
    }
    let (down, landed) = sent(&mut route, 5.1875, [0.0, 0.0, -0.4]);
    assert_eq!(landed, Navigation { time: 5.1875, phase: phases::LANDED, waypoint: -1 });
    assert!(down.position[2] > 0.0 && down.position[2] < 0.5, "{down:?}");
    let at_rest =
        Trajectory { time: 5.1875, position: down.position, yaw: down.yaw, landed: true, ..Trajectory::default() };
    assert_eq!(down, at_rest);
    for time in [5.25, 6.0, 100.0] {
        let said = route.step(&still(time, [0.0, 0.0, -0.4])).unwrap();
        let landed = Navigation { time, phase: phases::LANDED, waypoint: -1 };
        assert_eq!(said, Some((Trajectory { time, ..at_rest }, landed)), "at {time}");
    }
    // The same mission again changes nothing.
    route.hear(&[waypoint([0.0, 0.0, -2.0], 1.0, 0.0)], mission(0)).unwrap();
    assert_eq!(sent(&mut route, 101.0, [0.0, 0.0, -0.4]).1.phase, phases::LANDED);

    // A vehicle that goes on moving faster than 0.1 m/s, here 0.2 m/s, has not landed, however
    // long after its reference reached the ground; once it stops, a second later it has.
    let mut moving = landing();
    for n in 17..=128 {
        let time = f64::from(n) / 16.0;
        let estimate = Motion { time, velocity: [0.2, 0.0, 0.0], ..still(time, GROUND) };
        assert_eq!(moving.step(&estimate).unwrap().unwrap().1.phase, phases::LANDING, "at {time}");
    }
    assert_eq!(sent(&mut moving, 8.0625, GROUND).1.phase, phases::LANDING);
    assert_eq!(sent(&mut moving, 9.0, GROUND).1.phase, phases::LANDING);
    assert_eq!(sent(&mut moving, 9.0625, GROUND).1.phase, phases::LANDED);
}

#[test]
fn while_it_is_landed_it_says_so_for_every_estimate_until_it_is_told_to_fly() {
    // Taken off, flown to a waypoint, told to land there, landed, told to fly again and taken off,
    // and landed again: an estimate every sixteenth of a second, of a vehicle on the ground. Every
    // estimate is answered. What is sent with LANDED, and only that, says it has landed, at rest
    // where it landed, from when it has landed until it is told to fly again at 20 s.
    let mut route = route();
    route.hear(&[waypoint([2.0, 0.0, -2.0], 1.0, 0.0)], mission(0)).unwrap();
    let mut said = Vec::new();
    for n in 0..800 {
        let time = f64::from(n) / 16.0;
        if n == 160 || n == 480 {
            route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
        }
        if n == 320 {
            route.set(settings()).unwrap();
        }
        if let Some((trajectory, navigation)) = route.step(&still(time, GROUND)).unwrap() {
            assert_eq!(trajectory.landed, navigation.phase == phases::LANDED, "at {time} s: {navigation:?}");
            said.push((time, trajectory.landed));
        }
    }
    assert_eq!(said.len(), 800);
    // Two spans of landed, each to the end of its landing: to 20 s, and to the end.
    let spans: Vec<(f64, f64)> = said
        .chunk_by(|one, other| one.1 == other.1)
        .filter(|span| span[0].1)
        .map(|span| (span[0].0, span[span.len() - 1].0))
        .collect();
    assert_eq!(spans.len(), 2, "{spans:?}");
    assert_eq!((spans[0].1, spans[1].1), (19.9375, 49.9375), "{spans:?}");
    assert!(spans[0].0 > 10.0 && spans[1].0 > 30.0, "{spans:?}");
}

#[test]
fn landed_past_a_half_turn_it_takes_off_again_facing_as_it_landed() {
    // Its second waypoint faces -3 rad, which from 3 rad is 2π - 3 the short way: there it lands,
    // 3.75 s each way, and then 2.5 m down from 8 s, past the ground by 12 s. An estimate says the
    // vehicle faces -3 rad, as a heading is; the takeoff goes on from the yaw it landed with.
    let facing = |position, yaw| Waypoint { yaw, ..waypoint(position, 1.0, 0.0) };
    let mut route = route();
    route.hear(&[facing([2.0, 0.0, -2.0], 3.0), facing([4.0, 0.0, -2.0], -3.0)], mission(0)).unwrap();
    sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
    let (held, _) = sent(&mut route, 8.0, [4.0, 0.0, -2.0]);
    let landed_yaw = std::f64::consts::TAU - 3.0;
    near(held.yaw, landed_yaw);
    route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
    assert_eq!(sent(&mut route, 12.0, [4.0, 0.0, -0.1]).1.phase, phases::LANDING);
    let (down, landed) = sent(&mut route, 13.0, [4.0, 0.0, -0.1]);
    assert_eq!(landed.phase, phases::LANDED);
    near(down.yaw, landed_yaw);
    route.set(settings()).unwrap();
    let half = -1.5f64;
    let turned = Motion {
        time: 14.0,
        position: [4.0, 0.0, -0.1],
        attitude: [0.0, 0.0, half.sin(), half.cos()],
        ..Motion::ORIGIN
    };
    let (again, navigation) = route.step(&turned).unwrap().unwrap();
    assert_eq!(navigation.phase, phases::TAKING_OFF);
    near(again.yaw, landed_yaw);
}

/// A route flying the first of `three()` from the air, stepped to 2 s: halfway there.
fn mid_leg() -> Route {
    let mut route = route();
    route.hear(&three(), mission(1)).unwrap();
    sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
    sent(&mut route, 1.875, [0.0, 0.0, -2.0]);
    route
}

/// What `route` sends from here on, at each of `times`.
fn flown(mut route: Route, times: &[f64]) -> Vec<Option<(Trajectory, Navigation)>> {
    times.iter().map(|&time| route.step(&still(time, [0.0, 0.0, -2.0])).unwrap()).collect()
}

const LATER: [f64; 6] = [2.0, 3.0, 5.0, 9.0, 20.0, 40.0];

#[test]
fn the_same_revision_repeat_and_waypoints_are_the_same_mission_and_change_nothing() {
    let mut heard = mid_leg();
    heard.hear(&three(), mission(1)).unwrap();
    assert_eq!(flown(heard, &LATER), flown(mid_leg(), &LATER));
}

#[test]
fn other_waypoints_another_revision_or_another_repeat_is_a_new_mission() {
    // Each is flown from its first waypoint, braking from what was sent: halfway along at 1 m/s,
    // the brake takes 0.15 s and stops 0.075 m on. Other waypoints under the same revision are
    // what a planner that started again sends; the same waypoints under another revision, or
    // another repeat, are flown again from the first, from where the brake stopped.
    let (elsewhere, three) = ([waypoint([-5.0, 0.0, -2.0], 1.0, 0.0)], three());
    let cases: [(&[Waypoint], Mission); 3] =
        [(&elsewhere, mission(1)), (&three, mission(2)), (&three, Mission { revision: 1, repeat: true })];
    for (waypoints, heard) in cases {
        let mut route = mid_leg();
        route.hear(waypoints, heard).unwrap();
        let (braked, navigation) = sent(&mut route, 1.875 + 0.15, [0.0, 0.0, -2.0]);
        close(braked.position, [1.075, 0.0, -2.0]);
        assert_eq!((navigation.phase, navigation.waypoint), (phases::FLYING, 0), "{heard:?}");
        assert_ne!(flown(route, &LATER), flown(mid_leg(), &LATER), "{heard:?}");
    }
}

#[test]
fn another_revision_higher_or_lower_is_a_new_mission() {
    // Halfway along at 1 m/s, it brakes from what it was sending, 0.075 m in 0.15 s, and flies
    // from there to the new first waypoint: 6.075 m back, 1.875 × 6.075 s.
    for revision in [0, 2] {
        let mut route = mid_leg();
        route.hear(&[waypoint([-5.0, 0.0, -2.0], 1.0, 0.0)], mission(revision)).unwrap();
        let (trajectory, navigation) = sent(&mut route, 1.875 + 0.15, [0.0, 0.0, -2.0]);
        close(trajectory.position, [1.075, 0.0, -2.0]);
        assert_eq!(navigation.waypoint, 0);
        let arrives = 1.875 + 0.15 + 1.875 * 6.075;
        let (there, navigation) = sent(&mut route, arrives + 1e-6, [0.0, 0.0, -2.0]);
        close(there.position, [-5.0, 0.0, -2.0]);
        assert_eq!(navigation.phase, phases::HOLDING);
    }
}

#[test]
fn a_mission_it_cannot_fly_is_refused_by_name_and_changes_nothing() {
    let good = waypoint([3.0, 0.0, -2.0], 1.0, 0.0);
    // 10 km at 1e-305 m/s would take longer than any time there is.
    let far = Waypoint { position: [10_000.0, 0.0, -2.0], speed: 1e-305, ..good };
    let cases: [(Vec<Waypoint>, bool, Refusal); 12] = [
        (vec![], false, Refusal::Empty),
        (vec![good, Waypoint { position: [0.0, f64::NAN, 0.0], ..good }], false, Refusal::NotFinite { waypoint: 1 }),
        (vec![Waypoint { yaw: f64::INFINITY, ..good }], false, Refusal::NotFinite { waypoint: 0 }),
        (vec![Waypoint { speed: f64::NAN, ..good }], false, Refusal::NotFinite { waypoint: 0 }),
        (vec![Waypoint { hold_seconds: f64::INFINITY, ..good }], false, Refusal::NotFinite { waypoint: 0 }),
        (vec![good, good, Waypoint { speed: 0.0, ..good }], false, Refusal::Speed { waypoint: 2, speed: 0.0 }),
        (vec![Waypoint { speed: -1.0, ..good }], false, Refusal::Speed { waypoint: 0, speed: -1.0 }),
        (vec![Waypoint { hold_seconds: -0.5, ..good }], false, Refusal::Hold { waypoint: 0, seconds: -0.5 }),
        // The first waypoint that cannot be flown is the one named.
        (
            vec![good, Waypoint { speed: 0.0, ..good }, Waypoint { yaw: f64::NAN, ..good }],
            false,
            Refusal::Speed { waypoint: 1, speed: 0.0 },
        ),
        // Each leg from one waypoint to the next is tried, and refused by the waypoint it goes to:
        // after the last, round to the first again if it repeats.
        (vec![good, far], false, Refusal::Leg { waypoint: 1, error: Error::NotFinite }),
        (vec![far, good], true, Refusal::Leg { waypoint: 0, error: Error::NotFinite }),
        (vec![good, good], true, Refusal::NoTime),
    ];
    for (waypoints, repeat, refusal) in cases {
        let mut route = mid_leg();
        assert_eq!(route.hear(&waypoints, Mission { revision: 7, repeat }), Err(refusal));
        assert_eq!(flown(route, &LATER), flown(mid_leg(), &LATER), "{refusal:?}");
    }
    // Not repeating, the way back to the first is never flown, and not tried.
    assert_eq!(route().hear(&[far, good], mission(0)), Ok(()));
    // Before any mission, it stays silent.
    let mut silent = route();
    assert_eq!(silent.hear(&[], mission(0)), Err(Refusal::Empty));
    assert_eq!(silent.step(&still(0.0, GROUND)), Ok(None));
}

#[test]
fn a_refusal_says_what_is_wrong() {
    assert_eq!(Refusal::Empty.to_string(), "the mission has no waypoints");
    assert_eq!(Refusal::NotFinite { waypoint: 3 }.to_string(), "waypoint 3 has a number that is not finite");
    assert_eq!(
        Refusal::Speed { waypoint: 1, speed: 0.0 }.to_string(),
        "waypoint 1's speed is 0: it must be more than zero"
    );
    assert_eq!(
        Refusal::Hold { waypoint: 0, seconds: -2.0 }.to_string(),
        "waypoint 0 holds for -2 s: it must be 0 or more"
    );
    assert_eq!(
        Refusal::Leg { waypoint: 2, error: Error::NotFinite }.to_string(),
        "the leg to waypoint 2 cannot be made: a position, heading, turn or time is not a finite number, or is too large"
    );
    assert_eq!(
        Refusal::NoTime.to_string(),
        "it repeats, and goes round in no time: its waypoints are all one place, facing one way, with no holds"
    );
}

#[test]
fn an_estimate_of_the_last_time_or_less_than_a_second_before_it_is_passed_over() {
    // Nothing is sent for it, and nothing changes: as if it had not come.
    let mut route = mid_leg();
    for time in [1.875, 1.874, 1.0, 0.876] {
        assert_eq!(route.step(&still(time, [0.0, 0.0, -2.0])), Ok(None), "at {time}");
    }
    assert_eq!(flown(route, &LATER), flown(mid_leg(), &LATER));
}

#[test]
fn an_estimate_a_second_or_more_before_the_last_is_another_world_and_starts_it_again() {
    // The world started again: it forgets its mission and is silent until it hears one, and the
    // mission it last flew is a new one now.
    let mut route = mid_leg();
    assert_eq!(route.step(&still(0.875, [0.0, 0.0, -2.0])), Ok(None));
    assert_eq!(route.step(&still(1.0, [0.0, 0.0, -2.0])), Ok(None));
    route.hear(&three(), mission(1)).unwrap();
    let (start, navigation) = sent(&mut route, 1.5, [0.0, 0.0, -2.0]);
    assert_eq!((start.position, navigation.phase, navigation.waypoint), ([0.0, 0.0, -2.0], phases::FLYING, 0));
}

#[test]
fn an_estimate_that_is_not_a_number_is_refused_and_changes_nothing() {
    let refused = [
        still(f64::NAN, [0.0, 0.0, -2.0]),
        still(3.0, [f64::NAN, 0.0, -2.0]),
        Motion { velocity: [0.0, f64::INFINITY, 0.0], ..still(3.0, [0.0, 0.0, -2.0]) },
        Motion { attitude: [0.0, 0.0, f64::NAN, 1.0], ..still(3.0, [0.0, 0.0, -2.0]) },
    ];
    for estimate in refused {
        let mut route = mid_leg();
        let problem = route.step(&estimate).unwrap_err();
        assert!(problem.contains("estimate"), "{problem}");
        assert_eq!(flown(route, &LATER), flown(mid_leg(), &LATER), "{estimate:?}");
    }
    let problem = mid_leg().step(&still(f64::NAN, GROUND)).unwrap_err();
    assert!(problem.contains("time"), "{problem}");
}

#[test]
fn its_yaw_turns_the_short_way_across_a_half_turn_and_never_jumps() {
    // From 3 to -3 is 0.28 rad the short way, through π: it goes on to 2π - 3 and holds there,
    // and turns back to 3 for the next. Then a repeating square turning a quarter at each corner
    // goes round by 2π each lap, never wrapped.
    let facing = |position, yaw| Waypoint { yaw, ..waypoint(position, 1.0, 0.5) };
    let tau = std::f64::consts::TAU;
    let mut route = route();
    let turns = [facing([2.0, 0.0, -2.0], 3.0), facing([4.0, 0.0, -2.0], -3.0), facing([6.0, 0.0, -2.0], 3.0)];
    route.hear(&turns, mission(0)).unwrap();
    let mut yaws = Vec::new();
    for step in 0..=20_000 {
        let time = f64::from(step) / 1000.0;
        yaws.push((time, sent(&mut route, time, [0.0, 0.0, -2.0])));
    }
    for pair in yaws.windows(2) {
        let (before, after) = (pair[0].1.0.yaw, pair[1].1.0.yaw);
        assert!((after - before).abs() <= 10.0 * 0.001 * (1.0 + 1e-9), "{before} to {after} at {}", pair[1].0);
    }
    // At the second: 3.75 s, 0.5 s, 3.75 s, then held.
    let held = yaws.iter().find(|(time, _)| *time == 8.1).unwrap().1;
    assert_eq!(held.1.waypoint, 1);
    near(held.0.yaw, tau - 3.0);
    near(yaws.last().unwrap().1.0.yaw, 3.0);

    let quarter = std::f64::consts::FRAC_PI_2;
    let mut square = route_square(quarter);
    let mut corners = Vec::new();
    let mut last = 0.0;
    for step in 0..=80_000 {
        let time = f64::from(step) / 1000.0;
        let (trajectory, navigation) = sent(&mut square, time, [0.0, 0.0, -2.0]);
        assert!((trajectory.yaw - last).abs() <= 10.0 * 0.001 * (1.0 + 1e-9), "{last} to {} at {time}", trajectory.yaw);
        last = trajectory.yaw;
        if navigation.phase == phases::HOLDING && navigation.waypoint == 3 && corners.last() != Some(&trajectory.yaw) {
            corners.push(trajectory.yaw);
        }
    }
    // Each lap is four legs of 3.75 s and four holds of 0.5 s: 17 s, so four laps and more.
    assert!(corners.len() >= 4, "{corners:?}");
    for (lap, yaw) in corners.iter().enumerate() {
        assert!((yaw - tau * (lap + 1) as f64).abs() <= 1e-9, "lap {lap}: {yaw}");
    }
}

/// A square of 2 m sides at 2 m up, flown round from its last corner, turning a quarter to the
/// right at each corner, round and round.
fn route_square(quarter: f64) -> Route {
    let corner = |position, yaw| Waypoint { yaw, ..waypoint(position, 1.0, 0.5) };
    let mut route = route();
    let corners = [
        corner([2.0, 0.0, -2.0], quarter),
        corner([2.0, 2.0, -2.0], 2.0 * quarter),
        corner([0.0, 2.0, -2.0], -quarter),
        corner([0.0, 0.0, -2.0], 0.0),
    ];
    route.hear(&corners, Mission { revision: 0, repeat: true }).unwrap();
    route
}

#[test]
fn it_keeps_its_limits_and_each_waypoints_speed_over_a_whole_mission() {
    // Taking off and flying three waypoints, the second asking for more than the limits allow,
    // with every profile: sampled every millisecond, no speed passes the least of the limits'
    // and the waypoint's, and no rate passes its limit. Each leg turns little enough for its
    // speed to bind: the second, 9.2 m turning 0.5 rad, is held to 3 / 9.2 of its way a second by
    // its speed and to 0.5 / 0.5 by its yaw rate.
    let limits = Limits { max_speed: 3.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 0.4 };
    let spline = triq_algorithm_path_managers::SplineLimits::default();
    let waypoints = [
        Waypoint { position: [4.0, 0.0, -2.0], yaw: 1.0, speed: 1.0, hold_seconds: 0.5, hold_forever: false },
        Waypoint { position: [4.0, 9.0, -4.0], yaw: 1.5, speed: 10.0, hold_seconds: 0.0, hold_forever: false },
        Waypoint { position: [0.0, 0.0, -2.0], yaw: 3.0, speed: 2.0, hold_seconds: 0.0, hold_forever: false },
    ];
    for profile in [Profile::Quintic, Profile::Trapezoidal, Profile::Spline(spline)] {
        let mut route = Route::new(RouteSettings { profile, limits, ..RouteSettings::default() }).unwrap();
        route.hear(&waypoints, mission(0)).unwrap();
        let length = |vector: [f64; 3]| vector[0].hypot(vector[1]).hypot(vector[2]);
        let within = |value: f64, limit: f64| value <= limit * (1.0 + 1e-9) + 1e-12;
        let (mut fastest, mut last) = ([0.0f64; 3], None);
        for step in 0..=60_000 {
            let time = f64::from(step) / 1000.0;
            let (trajectory, navigation) = sent(&mut route, time, GROUND);
            let speed = length(trajectory.velocity);
            let limit = match navigation.phase {
                phases::FLYING => limits.max_speed.min(waypoints[navigation.waypoint as usize].speed),
                phases::TAKING_OFF => limits.max_speed.min(RouteSettings::default().takeoff_speed),
                _ => limits.max_speed,
            };
            assert!(within(speed, limit), "{profile:?} at {time}: {speed} over {limit}");
            if navigation.phase == phases::FLYING {
                let fastest = &mut fastest[navigation.waypoint as usize];
                *fastest = fastest.max(speed);
            }
            last = Some(navigation);
            assert!(within(length(trajectory.acceleration), limits.max_acceleration), "{profile:?} at {time}");
            assert!(within(trajectory.yaw_rate.abs(), limits.max_yaw_rate), "{profile:?} at {time}");
            assert!(within(trajectory.yaw_acceleration.abs(), limits.max_yaw_acceleration), "{profile:?} at {time}");
            if let Profile::Spline(spline) = profile {
                assert!(within(length(trajectory.jerk), spline.max_jerk), "{profile:?} at {time}");
                assert!(within(length(trajectory.snap), spline.max_snap), "{profile:?} at {time}");
            }
        }
        // Each leg is long enough to reach its speed, and the mission was flown to its end.
        assert!(fastest[0] > 0.99 && fastest[1] > 2.99 && fastest[2] > 1.99, "{profile:?}: {fastest:?}");
        assert_eq!(last, Some(Navigation { time: 60.0, phase: phases::HOLDING, waypoint: 2 }));
    }
}

#[test]
fn its_settings_read_as_json_with_any_of_them_and_refuse_what_they_do_not_know() {
    let read = |text: &str| serde_json::from_str::<RouteSettings>(text);
    let defaults = RouteSettings::default();
    assert_eq!(
        defaults,
        RouteSettings {
            profile: Profile::Quintic,
            limits: Limits::default(),
            action: Action::Fly,
            ground: 0.0,
            takeoff_height: 2.0,
            takeoff_speed: 0.5,
            takeoff_hold_seconds: 1.0,
            landing_speed: 0.4,
            landing_depth: 0.5,
            settle_speed: 0.1,
            settle_seconds: 1.0,
            min_height: 0.5,
        }
    );
    assert_eq!(read("{}").unwrap(), defaults);
    let typed = read(r#"{"action": "go_on", "takeoff_height": 3, "limits": {"max_speed": 2}}"#).unwrap();
    assert_eq!(
        typed,
        RouteSettings {
            action: Action::GoOn,
            takeoff_height: 3.0,
            limits: Limits { max_speed: 2.0, ..Limits::default() },
            ..defaults
        }
    );
    for (name, action) in [
        ("fly", Action::Fly),
        ("hold", Action::Hold),
        ("go_on", Action::GoOn),
        ("return", Action::Return),
        ("land", Action::Land),
    ] {
        assert_eq!(read(&format!(r#"{{"action": "{name}"}}"#)).unwrap().action, action);
    }
    assert!(read(r#"{"takeof_height": 3}"#).is_err());
    assert!(read(r#"{"action": "hover"}"#).is_err());
    assert!(read(r#"{"limits": {"max_sped": 2}}"#).is_err());
}

#[test]
fn bad_settings_are_refused_by_name_and_the_old_ones_stay() {
    let problem = |settings: RouteSettings| Route::new(settings).unwrap_err();
    let more = |name: &str, value: &str| format!("{name} is {value}: it must be a number more than zero");
    let some = |name: &str, value: &str| format!("{name} is {value}: it must be 0 or more");
    assert_eq!(problem(RouteSettings { takeoff_height: 0.0, ..settings() }), more("takeoff_height", "0"));
    assert_eq!(problem(RouteSettings { takeoff_height: f64::NAN, ..settings() }), more("takeoff_height", "NaN"));
    assert_eq!(problem(RouteSettings { takeoff_speed: -1.0, ..settings() }), more("takeoff_speed", "-1"));
    assert_eq!(problem(RouteSettings { takeoff_hold_seconds: -1.0, ..settings() }), some("takeoff_hold_seconds", "-1"));
    assert_eq!(problem(RouteSettings { landing_speed: 0.0, ..settings() }), more("landing_speed", "0"));
    assert_eq!(problem(RouteSettings { landing_depth: -0.5, ..settings() }), some("landing_depth", "-0.5"));
    assert_eq!(problem(RouteSettings { settle_speed: f64::INFINITY, ..settings() }), more("settle_speed", "inf"));
    assert_eq!(problem(RouteSettings { settle_seconds: -1.0, ..settings() }), some("settle_seconds", "-1"));
    assert_eq!(
        problem(RouteSettings { ground: f64::INFINITY, ..settings() }),
        "ground is inf: it must be a finite number"
    );
    assert_eq!(
        problem(RouteSettings { limits: Limits { max_speed: 0.0, ..Limits::default() }, ..settings() }),
        "max_speed is 0: it must be a number more than zero"
    );
    let spline = triq_algorithm_path_managers::SplineLimits { max_jerk: -1.0, ..Default::default() };
    assert_eq!(
        problem(RouteSettings { profile: Profile::Spline(spline), ..settings() }),
        "max_jerk is -1: it must be a number more than zero"
    );
    // Refused while it flies, they change nothing: not even an action beside them.
    let mut route = mid_leg();
    let refused = RouteSettings { action: Action::Land, takeoff_height: -1.0, ..settings() };
    assert!(route.set(refused).is_err());
    assert_eq!(flown(route, &LATER), flown(mid_leg(), &LATER));
}

#[test]
fn it_takes_off_and_lands_at_speeds_of_its_own() {
    // By default, 2 m up at 0.5 m/s, 1.875 × 2 / 0.5 = 7.5 s, and 2.5 m down at 0.4 m/s,
    // 1.875 × 2.5 / 0.4 = 11.72 s: neither so short that its acceleration binds, √(10/√3 × 2.5 /
    // 2.5) = 2.4 s. Each is at its speed halfway, and passes 0.1 m above the ground, 0.76 of the
    // way down, at 0.33 m/s.
    let mut route = Route::new(RouteSettings::default()).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -2.0], 3.0, 0.0)], mission(0)).unwrap();
    let speed =
        |trajectory: &Trajectory| trajectory.velocity[0].hypot(trajectory.velocity[1]).hypot(trajectory.velocity[2]);
    let mut fastest = 0.0f64;
    for n in 0..7500 {
        let (trajectory, navigation) = sent(&mut route, f64::from(n) / 1000.0, GROUND);
        assert_eq!(navigation.phase, phases::TAKING_OFF);
        fastest = fastest.max(speed(&trajectory));
    }
    near(fastest, 0.5);
    sent(&mut route, 10.0, GROUND);
    route.set(RouteSettings { action: Action::Land, ..RouteSettings::default() }).unwrap();
    // A vehicle that does not stop, so that it has not landed by the end.
    let (mut fastest, mut passing) = (0.0f64, None);
    for n in 10_001..=21_718 {
        let time = f64::from(n) / 1000.0;
        let moving = Motion { time, velocity: [0.5, 0.0, 0.0], ..Motion::ORIGIN };
        let (trajectory, navigation) = route.step(&moving).unwrap().unwrap();
        assert_eq!(navigation.phase, phases::LANDING);
        fastest = fastest.max(speed(&trajectory));
        if trajectory.position[2] >= -0.1 && passing.is_none() {
            passing = Some(speed(&trajectory));
        }
    }
    assert!((fastest - 0.4).abs() < 1e-6, "{fastest}");
    let passing = passing.unwrap();
    assert!((passing - 0.334).abs() < 0.001, "{passing}");
}

#[test]
fn after_a_gap_in_the_estimates_it_is_where_its_timetable_says() {
    // A lap there and back is 9.5 s, four steps; 10 000 s on is over a thousand laps.
    let mut stepped = there_and_back(true);
    let mut leapt = there_and_back(true);
    let mut last = None;
    for n in 0..=20_000 {
        last = Some(sent(&mut stepped, f64::from(n) / 2.0, [0.0, 0.0, -2.0]));
    }
    sent(&mut leapt, 0.0, [0.0, 0.0, -2.0]);
    assert_eq!(Some(sent(&mut leapt, 10_000.0, [0.0, 0.0, -2.0])), last);
}

#[test]
fn when_the_way_on_cannot_be_made_it_holds_says_why_and_tries_again_when_told_to_fly() {
    // A yaw rate limit of 1e-308 rad/s takes off, straight up, but cannot turn 3 rad to the
    // waypoint above it: that leg would take longer than any time there is. At the end of the
    // takeoff's hold, 4.75 s, it holds where it is, and the estimate is answered.
    let stiff = RouteSettings { limits: Limits { max_yaw_rate: 1e-308, ..settings().limits }, ..settings() };
    let mut route = Route::new(stiff).unwrap();
    route.hear(&[Waypoint { yaw: 3.0, ..waypoint([0.0, 0.0, -2.0], 1.0, 0.0) }], mission(0)).unwrap();
    sent(&mut route, 0.0, GROUND);
    assert_eq!(route.stuck(), None);
    let (held, navigation) = sent(&mut route, 5.0, GROUND);
    assert_eq!(
        (held.position, held.velocity, navigation.phase, navigation.waypoint),
        ([0.0, 0.0, -2.0], [0.0; 3], phases::HOLDING, -1)
    );
    assert_eq!(route.stuck(), Some(Error::NotFinite));
    assert_eq!(sent(&mut route, 6.0, GROUND).1.phase, phases::HOLDING);
    // Told to fly again as it is, it tries, and cannot: the settings are refused, and it holds.
    assert!(route.set(stiff).is_err());
    assert_eq!(route.stuck(), Some(Error::NotFinite));
    // Told to fly with limits that can turn, it flies on, from 6 s.
    route.set(settings()).unwrap();
    assert_eq!(route.stuck(), None);
    let (turning, navigation) = sent(&mut route, 6.5, GROUND);
    assert_eq!((navigation.phase, navigation.waypoint), (phases::FLYING, 0));
    assert!(turning.yaw > 0.0 && turning.yaw < 3.0);
}

#[test]
fn returned_it_faces_the_way_it_started() {
    // Facing east when it starts, 2 m up; north at its waypoint, 4 m north; back above where it
    // started, east again, turning the short way.
    let quarter = std::f64::consts::FRAC_PI_4;
    let east =
        Motion { position: [0.0, 0.0, -2.0], attitude: [0.0, 0.0, quarter.sin(), quarter.cos()], ..Motion::ORIGIN };
    let mut route = route();
    route.hear(&[Waypoint { hold_forever: true, ..waypoint([4.0, 0.0, -2.0], 1.0, 0.0) }], mission(0)).unwrap();
    route.step(&east).unwrap();
    let (there, _) = sent(&mut route, 10.0, [4.0, 0.0, -2.0]);
    near(there.yaw, 0.0);
    route.set(RouteSettings { action: Action::Return, ..settings() }).unwrap();
    let (back, navigation) = sent(&mut route, 20.0, [0.0, 0.0, -2.0]);
    assert_eq!((back.position, navigation.phase, navigation.waypoint), ([0.0, 0.0, -2.0], phases::HOLDING, -1));
    near(back.yaw, std::f64::consts::FRAC_PI_2);
}

#[test]
fn new_limits_apply_from_the_next_leg_and_the_leg_being_flown_goes_on_as_it_was() {
    // Slower by half from 1.875 s, halfway along the first leg: that leg ends at 3.75 s as it was
    // planned, its hold as well, and the next, 4 m, takes 1.875 × 4 / 0.25 = 30 s, not 15.
    let slower = RouteSettings { limits: Limits { max_speed: 0.25, ..settings().limits }, ..settings() };
    let mut route = mid_leg();
    route.set(slower).unwrap();
    let unchanged = [2.0, 3.0, 3.75, 5.0];
    assert_eq!(flown(route.clone(), &unchanged), flown(mid_leg(), &unchanged));
    assert_eq!(sent(&mut route, 5.25, [0.0, 0.0, -2.0]).1.waypoint, 1);
    let (halfway, _) = sent(&mut route, 5.25 + 15.0, [0.0, 0.0, -2.0]);
    close(halfway.position, [2.0, 2.0, -2.0]);
    assert_eq!(sent(&mut route, 35.2, [0.0, 0.0, -2.0]).1.phase, phases::FLYING);
    assert_eq!(sent(&mut route, 35.25, [0.0, 0.0, -2.0]).1.phase, phases::HOLDING);
}
