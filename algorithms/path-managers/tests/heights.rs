//! The ground is not a place to hold: a path manager holds and flies no lower than `min_height`
//! above its ground, and only a landing goes lower.
//!
//! As in `tests/route.rs`, the limits are 1 m/s, 10 m/s², 10 rad/s and 100 rad/s², and it takes off
//! and lands at 1 m/s too, so a quintic leg of L metres takes 1.875 L / v, and halfway through it
//! is halfway along. The ground's down is 0, and the least height is the default, half a metre: a
//! down of -0.5. Estimates are of a vehicle on the ground at the origin, which the reference goes
//! on without, by time.
use triq_algorithm_path_managers::{Action, Limits, Profile, Refusal, Route, RouteSettings, SplineLimits};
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
fn settings_are_never_refused_for_the_mission_and_what_is_now_lower_is_flown_at_the_least_height() {
    // Holding 2 m up at its waypoint, from 8.5 s. The ground raised by 1.8 m puts the waypoint 0.2 m
    // above it: the settings are taken, the mission is told it is lower than the least height,
    // and the hold climbs to half a metre above the new ground, 2.3 m up. Told to land with a least
    // height of 2.5 m, under which the waypoint is lower still, it lands: an order to land is
    // never refused for a mission.
    let mut route = Route::new(settings()).unwrap();
    route.hear(&[waypoint([2.0, 0.0, -2.0])], mission(0)).unwrap();
    for n in 0..=144 {
        sent(&mut route, f64::from(n) / 16.0);
    }
    assert_eq!(route.low(), None);
    route.set(RouteSettings { ground: -1.8, ..settings() }).unwrap();
    assert!(
        matches!(route.low(), Some(Refusal::Low { waypoint: 0, height, least: 0.5 }) if (height - 0.2).abs() < 1e-12)
    );
    let (held, navigation) = sent(&mut route, 12.0);
    near(held.position, [2.0, 0.0, -2.3]);
    assert_eq!((navigation.phase, navigation.waypoint), (phases::HOLDING, 0));
    let land = RouteSettings { action: Action::Land, min_height: 2.5, takeoff_height: 3.0, ..settings() };
    route.set(land).unwrap();
    assert_eq!(route.low(), None, "landing, it flies no waypoint");
    assert_eq!(sent(&mut route, 12.0625).1.phase, phases::LANDING);
}

#[test]
fn new_settings_lift_a_stay_that_is_now_lower_than_the_least_height() {
    // Holding 0.665 m up at its waypoint from 7.25 s: up 2 m, a second's hold, and 1.335 m down in
    // 2.5 s. A least height of 1 m, or a ground raised by 0.3 m, puts the stay lower than the least
    // height: it climbs straight up to it, 1 m, or 0.8 m, and holds there. A hold told 0.665 m up
    // does the same.
    let low = || {
        let mut route = Route::new(settings()).unwrap();
        route.hear(&[waypoint([0.0, 0.0, -0.665])], mission(0)).unwrap();
        for n in 0..=128 {
            sent(&mut route, f64::from(n) / 16.0);
        }
        assert_eq!(
            route.step(&Motion { time: 8.0625, ..Motion::ORIGIN }).unwrap().unwrap().0.position,
            [0.0, 0.0, -0.665]
        );
        route
    };
    let cases = [
        (RouteSettings { min_height: 1.0, ..settings() }, -1.0),
        (RouteSettings { ground: -0.3, ..settings() }, -0.8),
        (RouteSettings { action: Action::Hold, min_height: 1.0, ..settings() }, -1.0),
    ];
    for (told, down) in cases {
        let mut route = low();
        route.set(told).unwrap();
        let (held, navigation) = sent(&mut route, 12.0);
        near(held.position, [0.0, 0.0, down]);
        assert_eq!(navigation.phase, phases::HOLDING, "{told:?}");
        near(sent(&mut route, 100.0).0.position, [0.0, 0.0, down]);
    }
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
fn told_to_return_low_away_from_where_it_started_it_climbs_first_and_then_goes_home() {
    // Up 2 m, a second, 4 m north in 7.5 s, holding there from 12.25 s; told to land at 13 s, 2.5 m
    // down in 4.6875 s. At 15.8125 s it is 0.6 of the way in time and 0.68 of the way down, 0.29 m
    // up. Told to return there, it climbs straight up to half a metre first, and then goes home,
    // 4 m south, at that height: nothing it sends further than a millimetre across from where it
    // was told is lower than half a metre.
    let mut route = Route::new(settings()).unwrap();
    route.hear(&[waypoint([4.0, 0.0, -2.0])], mission(0)).unwrap();
    for n in 0..=208 {
        sent(&mut route, f64::from(n) / 16.0);
    }
    route.set(RouteSettings { action: Action::Land, ..settings() }).unwrap();
    let mut told = None;
    for n in 209..=253 {
        told = Some(sent(&mut route, f64::from(n) / 16.0).0);
    }
    let told = told.unwrap();
    assert!(told.position[2] > -0.35 && told.position[2] < -0.25, "{told:?}");
    route.set(RouteSettings { action: Action::Return, ..settings() }).unwrap();
    for n in 254..=800 {
        let (trajectory, navigation) = sent(&mut route, f64::from(n) / 16.0);
        let across = (trajectory.position[0] - told.position[0]).hypot(trajectory.position[1] - told.position[1]);
        if across > 1e-3 {
            assert!(trajectory.position[2] <= -0.5 + 1e-9, "{navigation:?}: {trajectory:?}");
        }
    }
    let (back, navigation) = sent(&mut route, 60.0);
    assert_eq!((navigation.phase, navigation.waypoint), (phases::HOLDING, -1));
    near(back.position, [0.0, 0.0, -0.5]);
}

#[test]
fn a_hold_from_lower_climbs_no_faster_than_its_takeoff_speed() {
    // Taking off 2 m at 0.25 m/s, 15 s, at a quarter of its time it is 0.21 m up; held there, it
    // climbs to half a metre at no more than 0.25 m/s, where the limits allow 1 m/s, and reaches it.
    let slow = RouteSettings { takeoff_speed: 0.25, ..settings() };
    let mut route = Route::new(slow).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -2.0])], mission(0)).unwrap();
    for n in 0..=60 {
        sent(&mut route, f64::from(n) / 16.0);
    }
    route.set(RouteSettings { action: Action::Hold, ..slow }).unwrap();
    let mut fastest = 0.0f64;
    for n in 61..=400 {
        let (trajectory, _) = sent(&mut route, f64::from(n) / 16.0);
        fastest = fastest.max(trajectory.velocity[2].abs());
    }
    assert!(fastest <= 0.25 * (1.0 + 1e-9) && fastest > 0.2, "{fastest}");
    near(sent(&mut route, 30.0).0.position, [0.0, 0.0, -0.5]);
}

#[test]
fn a_return_from_lower_climbs_no_faster_than_its_takeoff_speed() {
    // As the hold above: taking off at 0.25 m/s, told to return 0.21 m up, above where it started,
    // it climbs to half a metre at no more than 0.25 m/s, where the limits allow 1 m/s.
    let slow = RouteSettings { takeoff_speed: 0.25, ..settings() };
    let mut route = Route::new(slow).unwrap();
    route.hear(&[waypoint([0.0, 0.0, -2.0])], mission(0)).unwrap();
    for n in 0..=60 {
        sent(&mut route, f64::from(n) / 16.0);
    }
    route.set(RouteSettings { action: Action::Return, ..slow }).unwrap();
    let mut fastest = 0.0f64;
    for n in 61..=400 {
        let (trajectory, _) = sent(&mut route, f64::from(n) / 16.0);
        fastest = fastest.max(trajectory.velocity[2].abs());
    }
    assert!(fastest <= 0.25 * (1.0 + 1e-9) && fastest > 0.2, "{fastest}");
    near(sent(&mut route, 30.0).0.position, [0.0, 0.0, -0.5]);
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
fn it_says_it_has_landed_of_a_slow_vehicle_however_high_once_its_reference_is_on_the_ground() {
    // Told to land at 5 s from 2 m up, 2.5 m down to the landing's depth in 4.6875 s, its reference
    // reaches the ground 0.8 of the way down, at u = 0.672 of the time (10u³ − 15u⁴ + 6u⁵ = 0.8), at
    // 8.15 s; the first estimate after is at 8.1875 s. A vehicle still, on the ground, or 0.6 m up
    // as one hovers whose follower has failed, or 12 m up, has landed a second after that estimate,
    // at 9.1875 s: nothing a path manager hears tells hovering from standing. Its follower sees for
    // itself whether the ground carries the vehicle before it lets go.
    for up in [0.0, 0.5, 0.6, 12.0] {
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
        assert_eq!(landed, Some(9.1875), "{up} m up");
    }
}

/// What a descent to the least height is told.
#[derive(Debug, Clone, Copy)]
enum Told {
    Hold,
    Return,
    Mission,
}

/// What a route at the defaults but for `profile` sends, an estimate every sixteenth of a second
/// for 100 s, its vehicle following exactly what it is sent: it takes off, flies to `from` metres up
/// 5 m north, holds a second, and comes straight down to the least height there, and holds. At
/// `told`, if any, it is told to hold, to return, or a new mission, 3 m up there.
fn down_to_the_least_height(profile: Profile, from: f64, told: Option<(f64, Told)>) -> Vec<(Trajectory, Navigation)> {
    let settings = RouteSettings { profile, ..RouteSettings::default() };
    let mut route = Route::new(settings).unwrap();
    let at =
        |down| Waypoint { position: [5.0, 0.0, down], yaw: 0.0, speed: 3.0, hold_seconds: 1.0, hold_forever: false };
    route.hear(&[at(-from), Waypoint { hold_forever: true, ..at(-0.5) }], mission(0)).unwrap();
    let mut estimate = Motion::ORIGIN;
    let mut sent = Vec::new();
    for n in 0..1600 {
        estimate.time = f64::from(n) / 16.0;
        match told {
            Some((time, Told::Hold)) if time == estimate.time => {
                route.set(RouteSettings { action: Action::Hold, ..settings }).unwrap();
            }
            Some((time, Told::Return)) if time == estimate.time => {
                route.set(RouteSettings { action: Action::Return, ..settings }).unwrap();
            }
            Some((time, Told::Mission)) if time == estimate.time => route.hear(&[at(-3.0)], mission(1)).unwrap(),
            _ => {}
        }
        let (trajectory, navigation) = route.step(&estimate).unwrap().unwrap();
        (estimate.position, estimate.velocity) = (trajectory.position, trajectory.velocity);
        sent.push((trajectory, navigation));
    }
    sent
}

#[test]
fn told_anything_in_a_descent_to_the_least_height_its_reference_goes_no_lower() {
    // A leg ends no lower than the least height, and stops there by itself. A brake from the leg
    // goes on further than the leg's own stop: a cubic brake 0.75·v·|v|/a, where a trapezoidal leg
    // stops in v²/2a. Coming down 9.5 m at 3 m/s, a trapezoid stops in 1.8 m at 2.5 m/s², and its
    // brake from the end of its cruise goes on 2.7 m, 0.9 m lower than the least height; coming down
    // 2.5 m, a quintic leg held to 2.5 m/s² peaks at 1.95 m/s, and braked 0.7 of its time in, at
    // 1.38 m/s with 0.41 m left, its brake goes on 0.57 m. So where the brake would come down lower
    // than the least height, there is no brake: the leg is let finish, and what it is told is done
    // from its end, at rest. Told to hold, to return home, or given a new mission at any moment of
    // the descent, its fastest among them, at any profile, from 10 m or 3 m, its reference is never
    // lower than half a metre.
    for profile in [Profile::Quintic, Profile::Trapezoidal, Profile::Spline(SplineLimits::default())] {
        for from in [10.0, 3.0] {
            let descent: Vec<f64> = down_to_the_least_height(profile, from, None)
                .iter()
                .filter(|(_, navigation)| (navigation.phase, navigation.waypoint) == (phases::FLYING, 1))
                .map(|(_, navigation)| navigation.time)
                .collect();
            assert!(descent.len() > 10, "{profile:?} from {from} m: {descent:?}");
            for told_at in descent {
                for told in [Told::Hold, Told::Return, Told::Mission] {
                    for (trajectory, navigation) in down_to_the_least_height(profile, from, Some((told_at, told))) {
                        let said = format!("{profile:?} from {from} m, told {told:?} at {told_at} s");
                        let low = navigation.time >= told_at && trajectory.position[2] > -0.5 + 1e-9;
                        assert!(!low, "{said}: {navigation:?} {trajectory:?}");
                    }
                }
            }
        }
    }
}
