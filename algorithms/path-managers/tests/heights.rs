//! The ground is not a place to hold: a path manager holds and flies no lower than `min_height`
//! above its ground, and only a landing goes lower.
//!
//! As in `tests/route.rs`, the limits are 1 m/s, 10 m/s², 10 rad/s and 100 rad/s², and it takes off
//! and lands at 1 m/s too, so a quintic leg of L metres takes 1.875 L / v, and halfway through it
//! is halfway along. The ground's down is 0, and the least height is the default, half a metre: a
//! down of -0.5. Estimates are of a vehicle on the ground at the origin, which the reference goes
//! on without, by time.
use triq_algorithm_path_managers::{Action, Limits, Refusal, Route, RouteSettings};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

fn settings() -> RouteSettings {
    RouteSettings {
        limits: Limits { max_speed: 1.0, max_acceleration: 10.0, max_yaw_rate: 10.0, max_yaw_acceleration: 100.0 },
        takeoff_speed: 1.0,
        landing_speed: 1.0,
        ..RouteSettings::default()
    }
}

fn waypoint(position: [f64; 3]) -> Waypoint {
    Waypoint { position, yaw: 0.0, speed: 1.0, hold_seconds: 0.0, hold_forever: false }
}

fn mission(revision: u64) -> Mission {
    Mission { revision, repeat: false }
}

fn sent(route: &mut Route, time: f64) -> (Trajectory, Navigation) {
    let estimate = Motion { time, ..Motion::ORIGIN };
    route.step(&estimate).unwrap().unwrap_or_else(|| panic!("nothing was sent at {time}"))
}

fn near(actual: [f64; 3], expected: [f64; 3]) {
    let off = (0..3).map(|axis| (actual[axis] - expected[axis]).abs()).fold(0.0, f64::max);
    assert!(off <= 1e-9, "{actual:?} is not {expected:?}");
}

#[test]
fn the_least_height_is_half_a_metre_by_default_and_the_takeoff_height_may_not_be_lower() {
    assert_eq!(RouteSettings::default().min_height, 0.5);
    let problem = |settings: RouteSettings| Route::new(settings).unwrap_err();
    assert_eq!(
        problem(RouteSettings { takeoff_height: 0.4, ..settings() }),
        "takeoff_height is 0.4 m: it must be no lower than min_height, 0.5 m"
    );
    assert_eq!(
        problem(RouteSettings { min_height: 3.0, ..settings() }),
        "takeoff_height is 2 m: it must be no lower than min_height, 3 m"
    );
    for (least, shown) in [(0.0, "0"), (-1.0, "-1"), (f64::NAN, "NaN")] {
        let refused = problem(RouteSettings { min_height: least, ..settings() });
        assert_eq!(refused, format!("min_height is {shown}: it must be a number more than zero"));
    }
    assert!(Route::new(RouteSettings { takeoff_height: 0.5, ..settings() }).is_ok());
    let typed: RouteSettings = serde_json::from_str(r#"{"min_height": 1.5}"#).unwrap();
    assert_eq!(typed, RouteSettings { min_height: 1.5, ..RouteSettings::default() });
}

#[test]
fn a_mission_with_a_waypoint_lower_than_the_least_height_is_refused_by_its_number() {
    // 0.4 m up is lower than half a metre; the ground itself, a down of 0, is the path planner's
    // default waypoint. Each is refused by its number, and the route goes on as it was: silent.
    let up = waypoint([2.0, 0.0, -2.0]);
    let cases = [
        (vec![up, waypoint([2.0, 0.0, -0.4])], Refusal::Low { waypoint: 1, height: 0.4, least: 0.5 }),
        (vec![waypoint([0.0; 3]), up], Refusal::Low { waypoint: 0, height: 0.0, least: 0.5 }),
        (vec![up, up, waypoint([1.0, 1.0, 3.0])], Refusal::Low { waypoint: 2, height: -3.0, least: 0.5 }),
    ];
    for (waypoints, refusal) in cases {
        let mut route = Route::new(settings()).unwrap();
        assert_eq!(route.hear(&waypoints, mission(0)), Err(refusal));
        assert_eq!(route.step(&Motion::ORIGIN), Ok(None));
    }
    // Half a metre up is not lower.
    assert_eq!(Route::new(settings()).unwrap().hear(&[waypoint([2.0, 0.0, -0.5])], mission(0)), Ok(()));
    // It is above the ground, wherever that is: 0.4 m above a ground 1 m up is lower.
    let mut raised = Route::new(RouteSettings { ground: -1.0, ..settings() }).unwrap();
    let refused = raised.hear(&[waypoint([2.0, 0.0, -1.4])], mission(0));
    assert!(matches!(refused, Err(Refusal::Low { waypoint: 0, height, least: 0.5 }) if (height - 0.4).abs() < 1e-12));
    // The refusal says what to do instead.
    assert_eq!(
        Refusal::Low { waypoint: 1, height: 0.4, least: 0.5 }.to_string(),
        "waypoint 1 is 0.4 m above the ground, lower than min_height, 0.5 m, which it holds and flies no lower \
         than: to come down, land, with the action \"land\""
    );
}

#[test]
fn settings_that_put_a_waypoint_of_its_mission_lower_than_the_least_height_are_refused() {
    // The ground raised by 1.8 m puts a waypoint 2 m up 0.2 m above it; a least height of 2.5 m
    // puts it lower too. Refused, they change nothing.
    let mut route = Route::new(settings()).unwrap();
    route.hear(&[waypoint([2.0, 0.0, -2.0])], mission(0)).unwrap();
    let before = route.clone();
    let raised = route.set(RouteSettings { ground: -1.8, ..settings() }).unwrap_err();
    assert!(raised.contains("waypoint 0") && raised.contains("min_height"), "{raised}");
    let higher = RouteSettings { min_height: 2.5, takeoff_height: 3.0, ..settings() };
    assert!(route.set(higher).unwrap_err().contains("waypoint 0"));
    assert_eq!(format!("{route:?}"), format!("{before:?}"));
    // A ground lowered is no matter.
    assert!(route.set(RouteSettings { ground: 1.0, ..settings() }).is_ok());
}

/// A route that took off from the ground and holds 2 m up, at its one waypoint, from 4.75 s.
fn holding() -> Route {
    let mut route = Route::new(settings()).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -2.0])], mission(0)).unwrap();
    for n in 0..=80 {
        sent(&mut route, f64::from(n) / 16.0);
    }
    route
}

#[test]
fn told_to_hold_in_the_last_of_a_landing_it_stops_the_landing_and_climbs_to_the_least_height() {
    // Told to land at 5 s, from 2 m up to 0.5 m below the ground, 2.5 m in 4.6875 s. At 8.5 s,
    // 3.5 s in, the reference is 0.89 of the way down, 0.24 m below the ground, going down at
    // 0.57 m/s. Told to hold there, it brakes, in 0.09 s and 2.5 cm, and climbs from there straight
    // up to half a metre above the ground, at no more than its takeoff speed, and holds there, at
    // rest, for ever: never LANDED. Told to hold higher, at 6 s, 1.83 m up, it holds where its
    // brake stops, as it did.
    let land = RouteSettings { action: Action::Land, ..settings() };
    let hold = RouteSettings { action: Action::Hold, ..settings() };
    let mut low = holding();
    low.set(land).unwrap();
    for n in 81..=135 {
        sent(&mut low, f64::from(n) / 16.0);
    }
    let (told, _) = sent(&mut low, 8.5);
    assert!(told.position[2] > 0.2 && told.position[2] < 0.3, "{told:?}");
    low.set(hold).unwrap();
    let mut lowest = told.position[2];
    for n in 137..=4000 {
        let (trajectory, navigation) = sent(&mut low, f64::from(n) / 16.0);
        assert_eq!((navigation.phase, navigation.waypoint), (phases::HOLDING, -1));
        lowest = lowest.max(trajectory.position[2]);
        // Braked by 8.6 s, and 0.76 m up in 1.43 s.
        if n >= 168 {
            near(trajectory.position, [0.0, 0.0, -0.5]);
            near(trajectory.velocity, [0.0; 3]);
        }
    }
    assert!(lowest < 0.3, "it went on down to {lowest}");

    let mut high = holding();
    high.set(land).unwrap();
    for n in 81..=96 {
        sent(&mut high, f64::from(n) / 16.0);
    }
    high.set(hold).unwrap();
    let (held, _) = sent(&mut high, 7.0);
    let (later, _) = sent(&mut high, 100.0);
    assert!(held.position[2] < -0.5 && held.position == later.position, "{held:?} {later:?}");
}

#[test]
fn told_to_hold_low_in_its_takeoff_it_climbs_to_the_least_height() {
    // 2 m up in 3.75 s: at 0.9375 s it is a quarter of the way in time and 0.21 m up. Held there,
    // it climbs on to half a metre and holds, and does not go on when the takeoff would have.
    let mut route = Route::new(settings()).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -2.0])], mission(0)).unwrap();
    for n in 0..=15 {
        sent(&mut route, f64::from(n) / 16.0);
    }
    route.set(RouteSettings { action: Action::Hold, ..settings() }).unwrap();
    for n in 16..=400 {
        let (trajectory, navigation) = sent(&mut route, f64::from(n) / 16.0);
        assert_eq!((navigation.phase, navigation.waypoint), (phases::HOLDING, -1));
        assert!(trajectory.position[2] >= -0.5 - 1e-12, "{trajectory:?}");
        if n >= 48 {
            near(trajectory.position, [0.0, 0.0, -0.5]);
        }
    }
}

#[test]
fn told_to_return_low_it_returns_at_the_least_height() {
    // Returning is to above where it started, at the height it is at once braked: low in a
    // takeoff, 0.21 m up, that is half a metre.
    let mut route = Route::new(settings()).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -2.0])], mission(0)).unwrap();
    for n in 0..=15 {
        sent(&mut route, f64::from(n) / 16.0);
    }
    route.set(RouteSettings { action: Action::Return, ..settings() }).unwrap();
    for n in 16..=400 {
        let (trajectory, _) = sent(&mut route, f64::from(n) / 16.0);
        assert!(trajectory.position[2] >= -0.5 - 1e-12, "{trajectory:?}");
    }
    let (back, navigation) = sent(&mut route, 30.0);
    assert_eq!((navigation.phase, navigation.waypoint), (phases::HOLDING, -1));
    near(back.position, [0.0, 0.0, -0.5]);
}

#[test]
fn told_to_fly_or_go_on_from_low_it_takes_off_first() {
    // From the last of a landing, as from a hold there, setting off again climbs to the height it
    // takes off to first, 2 m, as it always has: no lower than the least height.
    for action in [Action::Fly, Action::GoOn] {
        let mut route = holding();
        route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
        for n in 81..=136 {
            sent(&mut route, f64::from(n) / 16.0);
        }
        route.set(RouteSettings { action, ..settings() }).unwrap();
        assert_eq!(sent(&mut route, 8.5625).1.phase, phases::TAKING_OFF, "{action:?}");
        let (up, navigation) = sent(&mut route, 20.0);
        assert_eq!((up.position, navigation.phase), ([0.0, 0.0, -2.0], phases::HOLDING), "{action:?}");
    }
}

#[test]
fn it_does_not_say_it_has_landed_of_a_vehicle_higher_than_its_landing_depth() {
    // Told to land at 5 s from 2 m up, 2.5 m down to the landing's depth in 4.6875 s, its reference
    // reaches the ground 0.8 of the way down, at u = 0.672 of the time (10u³ − 15u⁴ + 6u⁵ = 0.8), at
    // 8.15 s; the first estimate after is at 8.1875 s. A vehicle still 0.6 m up, as one whose
    // follower has failed hovers, is higher than that half metre: it never says LANDED. One 0.5 m
    // up, no higher, has landed a second after that estimate, at 9.1875 s; so has one on it.
    for (up, lands) in [(0.6, false), (0.5, true), (0.0, true)] {
        let mut route = holding();
        route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
        let mut landed = None;
        for n in 81..=1600 {
            let time = f64::from(n) / 16.0;
            let (trajectory, navigation) =
                route.step(&Motion { time, position: [0.0, 0.0, -up], ..Motion::ORIGIN }).unwrap().unwrap();
            assert_eq!(trajectory.landed, navigation.phase == phases::LANDED);
            if navigation.phase == phases::LANDED && landed.is_none() {
                landed = Some(time);
            }
        }
        assert_eq!(landed.is_some(), lands, "{up} m up: {landed:?}");
        assert!(landed.is_none_or(|time| time == 9.1875), "{up} m up: {landed:?}");
    }
}
