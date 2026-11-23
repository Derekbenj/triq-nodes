//! The route a path manager flies, stepped by hand with estimates and missions: when it is
//! silent, what it sends at each moment by a timetable worked out from its legs, and what it
//! refuses.
//!
//! The limits are 1 m/s, 10 m/s², 10 rad/s and 100 rad/s². A quintic leg of L metres at v m/s
//! then takes 1.875 L / v whenever L is more than a fifth of a metre and it turns less than a
//! few radians: its speed binds before its acceleration, as √(10/√3 × L / 10) < 1.875 L / v
//! for those, and before its yaw limits (see `QuinticLeg`). Halfway through, it is halfway
//! along, at 1.875 L / T.
use triq_algorithm_path_managers::{Action, Error, Limits, ON_THE_GROUND, Profile, Refusal, Route, RouteSettings};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

fn settings() -> RouteSettings {
    RouteSettings {
        limits: Limits { max_speed: 1.0, max_acceleration: 10.0, max_yaw_rate: 10.0, max_yaw_acceleration: 100.0 },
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
fn it_takes_off_from_where_it_stands_and_only_from_the_ground() {
    // 0.15 m above the ground is on it, and it climbs 2 m from there; 0.25 m is in the air, and
    // it flies straight to the first waypoint. The ground may be anywhere.
    assert_eq!(ON_THE_GROUND, 0.2);
    let first = waypoint([2.0, 0.0, -5.0], 1.0, 0.0);
    let mut low = route();
    low.hear(&[first], mission(0)).unwrap();
    assert_eq!(sent(&mut low, 0.0, [0.0, 0.0, -0.15]).1.phase, phases::TAKING_OFF);
    close(sent(&mut low, 4.0, [0.0, 0.0, -0.15]).0.position, [0.0, 0.0, -2.15]);
    let mut high = route();
    high.hear(&[first], mission(0)).unwrap();
    assert_eq!(sent(&mut high, 0.0, [0.0, 0.0, -0.25]).1, Navigation { time: 0.0, phase: phases::FLYING, waypoint: 0 });
    let mut raised = Route::new(RouteSettings { ground: -1.0, ..settings() }).unwrap();
    raised.hear(&[first], mission(0)).unwrap();
    assert_eq!(sent(&mut raised, 0.0, [0.0, 0.0, -1.1]).1.phase, phases::TAKING_OFF);
    let mut beside = Route::new(RouteSettings { ground: -1.0, ..settings() }).unwrap();
    beside.hear(&[first], mission(0)).unwrap();
    assert_eq!(sent(&mut beside, 0.0, GROUND).1.phase, phases::TAKING_OFF);
}

#[test]
fn its_takeoff_climbs_and_holds_as_its_settings_say() {
    // 4 m up at 1 m/s is 1.875 × 4 = 7.5 s; then 0.5 s held.
    let mut route = Route::new(RouteSettings { takeoff_height: 4.0, takeoff_hold_seconds: 0.5, ..settings() }).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -4.0], 1.0, 0.0)], mission(0)).unwrap();
    assert_eq!(sent(&mut route, 0.0, GROUND).1.phase, phases::TAKING_OFF);
    assert_eq!(sent(&mut route, 7.4, GROUND).1.phase, phases::TAKING_OFF);
    let (up, holding) = sent(&mut route, 7.5, GROUND);
    assert_eq!((up.position, holding.phase), ([0.0, 0.0, -4.0], phases::TAKEOFF_HOLDING));
    assert_eq!(sent(&mut route, 7.9, GROUND).1.phase, phases::TAKEOFF_HOLDING);
    // The first waypoint is where it took off to: its leg takes no time, and it holds there.
    assert_eq!(sent(&mut route, 8.0, GROUND).1, Navigation { time: 8.0, phase: phases::HOLDING, waypoint: 0 });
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
fn a_repeating_mission_of_one_waypoint_stays_there() {
    for hold in [0.0, 2.0] {
        let mut route = route();
        route.hear(&[waypoint([2.0, 0.0, -2.0], 1.0, hold)], Mission { revision: 0, repeat: true }).unwrap();
        sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
        for time in [3.75, 5.0, 6.0, 7.0, 7.75, 100.0] {
            let (trajectory, navigation) = sent(&mut route, time, [0.0, 0.0, -2.0]);
            assert_eq!(
                navigation,
                Navigation { time, phase: phases::HOLDING, waypoint: 0 },
                "holding {hold} s, at {time}"
            );
            assert_eq!(trajectory.position, [2.0, 0.0, -2.0]);
        }
    }
}

#[test]
fn a_repeating_mission_that_goes_round_in_no_time_holds_at_its_last_waypoint() {
    // Two waypoints in one place with no holds: once there, a lap takes no time at all, and
    // going round again would never end. The first lap took 3.75 s getting there.
    let mut route = route();
    let both = [waypoint([2.0, 0.0, -2.0], 1.0, 0.0); 2];
    route.hear(&both, Mission { revision: 0, repeat: true }).unwrap();
    sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
    for time in [5.0, 6.0, 1e9] {
        assert_eq!(
            sent(&mut route, time, [0.0, 0.0, -2.0]).1,
            Navigation { time, phase: phases::HOLDING, waypoint: 1 }
        );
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
fn landing_ends_on_the_ground_landed_and_then_nothing_is_sent() {
    // Held 2 m up, told to land at 1 s: 2 m down takes 3.75 s, to 4.75 s. The vehicle is still
    // up there then, and the route goes on sending where the ground is until it is on it.
    let mut route = route();
    route.hear(&[waypoint([0.0, 0.0, -2.0], 1.0, 0.0)], mission(0)).unwrap();
    let up = [0.0, 0.0, -2.0];
    sent(&mut route, 0.0, up);
    sent(&mut route, 1.0, up);
    route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
    let (halfway, landing) = sent(&mut route, 1.0 + 1.875, up);
    close(halfway.position, [0.0, 0.0, -1.0]);
    assert_eq!(landing, Navigation { time: 2.875, phase: phases::LANDING, waypoint: -1 });
    // On the ground before the reference is: it is not landed until both are.
    assert_eq!(sent(&mut route, 3.0, [0.0, 0.0, -0.1]).1.phase, phases::LANDING);
    for time in [4.75, 6.0, 60.0] {
        let (trajectory, navigation) = sent(&mut route, time, [0.0, 0.0, -1.0]);
        assert_eq!((trajectory.position, navigation.phase), ([0.0, 0.0, 0.0], phases::LANDING));
    }
    let (down, landed) = sent(&mut route, 61.0, [0.0, 0.0, -0.1]);
    assert_eq!(down, Trajectory { time: 61.0, ..Trajectory::default() });
    assert_eq!(landed, Navigation { time: 61.0, phase: phases::LANDED, waypoint: -1 });
    for time in [61.5, 62.0, 100.0] {
        assert_eq!(route.step(&still(time, [0.0, 0.0, -0.1])), Ok(None));
    }
    // The same mission again changes nothing.
    route.hear(&[waypoint([0.0, 0.0, -2.0], 1.0, 0.0)], mission(0)).unwrap();
    assert_eq!(route.step(&still(101.0, [0.0, 0.0, -0.1])), Ok(None));
}

#[test]
fn landed_past_a_half_turn_it_takes_off_again_facing_as_it_landed() {
    // Its second waypoint faces -3 rad, which from 3 rad is 2π - 3 the short way: there it lands,
    // 3.75 s each way. An estimate says the vehicle faces -3 rad, as a heading is; the takeoff
    // goes on from the yaw it landed with.
    let facing = |position, yaw| Waypoint { yaw, ..waypoint(position, 1.0, 0.0) };
    let mut route = route();
    route.hear(&[facing([2.0, 0.0, -2.0], 3.0), facing([4.0, 0.0, -2.0], -3.0)], mission(0)).unwrap();
    sent(&mut route, 0.0, [0.0, 0.0, -2.0]);
    let (held, _) = sent(&mut route, 8.0, [4.0, 0.0, -2.0]);
    let landed_yaw = std::f64::consts::TAU - 3.0;
    near(held.yaw, landed_yaw);
    route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
    let (down, landed) = sent(&mut route, 12.0, [4.0, 0.0, -0.1]);
    assert_eq!((landed.phase, down.position), (phases::LANDED, [4.0, 0.0, 0.0]));
    near(down.yaw, landed_yaw);
    route.set(settings()).unwrap();
    let half = -1.5f64;
    let turned = Motion {
        time: 13.0,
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
fn the_same_revision_is_the_same_mission_and_changes_nothing() {
    let mut heard = mid_leg();
    let other = [waypoint([-5.0, 0.0, -2.0], 1.0, 0.0)];
    heard.hear(&other, mission(1)).unwrap();
    assert_eq!(flown(heard, &LATER), flown(mid_leg(), &LATER));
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
    let cases: [(Vec<Waypoint>, Refusal); 9] = [
        (vec![], Refusal::Empty),
        (vec![good, Waypoint { position: [0.0, f64::NAN, 0.0], ..good }], Refusal::NotFinite { waypoint: 1 }),
        (vec![Waypoint { yaw: f64::INFINITY, ..good }], Refusal::NotFinite { waypoint: 0 }),
        (vec![Waypoint { speed: f64::NAN, ..good }], Refusal::NotFinite { waypoint: 0 }),
        (vec![Waypoint { hold_seconds: f64::INFINITY, ..good }], Refusal::NotFinite { waypoint: 0 }),
        (vec![good, good, Waypoint { speed: 0.0, ..good }], Refusal::Speed { waypoint: 2, speed: 0.0 }),
        (vec![Waypoint { speed: -1.0, ..good }], Refusal::Speed { waypoint: 0, speed: -1.0 }),
        (vec![Waypoint { hold_seconds: -0.5, ..good }], Refusal::Hold { waypoint: 0, seconds: -0.5 }),
        // The first waypoint that cannot be flown is the one named.
        (
            vec![good, Waypoint { speed: 0.0, ..good }, Waypoint { yaw: f64::NAN, ..good }],
            Refusal::Speed { waypoint: 1, speed: 0.0 },
        ),
    ];
    for (waypoints, refusal) in cases {
        let mut route = mid_leg();
        assert_eq!(route.hear(&waypoints, mission(7)), Err(refusal));
        assert_eq!(flown(route, &LATER), flown(mid_leg(), &LATER), "{refusal:?}");
    }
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
        Refusal::Leg(Error::NotFinite).to_string(),
        "its first leg cannot be made: a position, heading, turn or time is not a finite number, or is too large"
    );
}

#[test]
fn time_that_goes_back_starts_it_again_as_a_new_one() {
    // The world started again: it forgets its mission and is silent until it hears one, and the
    // revision it last flew is a new mission now.
    let mut route = mid_leg();
    assert_eq!(route.step(&still(0.5, [0.0, 0.0, -2.0])), Ok(None));
    assert_eq!(route.step(&still(1.0, [0.0, 0.0, -2.0])), Ok(None));
    route.hear(&three(), mission(1)).unwrap();
    let (start, navigation) = sent(&mut route, 1.5, [0.0, 0.0, -2.0]);
    assert_eq!((start.position, navigation.phase, navigation.waypoint), ([0.0, 0.0, -2.0], phases::FLYING, 0));
    // An estimate of the same moment as the last is answered as that moment again.
    assert_eq!(sent(&mut route, 1.5, [0.0, 0.0, -2.0]).0, start);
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
        let mut fastest = [0.0f64; 3];
        for step in 0..=60_000 {
            let time = f64::from(step) / 1000.0;
            let (trajectory, navigation) = sent(&mut route, time, GROUND);
            let speed = length(trajectory.velocity);
            let limit = match navigation.phase {
                phases::FLYING => limits.max_speed.min(waypoints[navigation.waypoint as usize].speed),
                _ => limits.max_speed,
            };
            assert!(within(speed, limit), "{profile:?} at {time}: {speed} over {limit}");
            if navigation.phase == phases::FLYING {
                let fastest = &mut fastest[navigation.waypoint as usize];
                *fastest = fastest.max(speed);
            }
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
        assert_eq!(sent(&mut route, 60.0, GROUND).1, Navigation { time: 60.0, phase: phases::HOLDING, waypoint: 2 });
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
            takeoff_hold_seconds: 1.0,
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
    assert_eq!(
        problem(RouteSettings { takeoff_height: 0.0, ..settings() }),
        "takeoff_height is 0: it must be a number more than zero"
    );
    assert_eq!(
        problem(RouteSettings { takeoff_height: f64::NAN, ..settings() }),
        "takeoff_height is NaN: it must be a number more than zero"
    );
    assert_eq!(
        problem(RouteSettings { takeoff_hold_seconds: -1.0, ..settings() }),
        "takeoff_hold_seconds is -1: it must be 0 or more"
    );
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
