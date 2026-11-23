//! Each action, told from each phase, does what the README's table says.
//!
//! The vehicle starts on the ground at the origin and then follows exactly what it is sent, an
//! estimate every sixteenth of a second. With 1 m/s and 10 m/s², a quintic leg of L metres takes
//! 1.875 L s (see `tests/route.rs`), so the mission's timetable is: taking off 0 to 3.75 s,
//! holding there to 4.75 s, flying 4 m to the first waypoint to 12.25 s, holding there 2 s to
//! 14.25 s, flying 4 m to the second to 21.75 s, and holding there until told to go on.
//!
//! At 8 s it is 1.506 m along the first leg at 0.965 m/s: a brake from there takes 0.145 s and
//! stops 1.576 m along.
use triq_algorithm_path_managers::{Action, Limits, Route, RouteSettings};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

const DT: f64 = 1.0 / 16.0;

fn settings() -> RouteSettings {
    RouteSettings {
        limits: Limits { max_speed: 1.0, max_acceleration: 10.0, max_yaw_rate: 10.0, max_yaw_acceleration: 100.0 },
        ..RouteSettings::default()
    }
}

fn waypoints() -> [Waypoint; 3] {
    let waypoint =
        |position, hold_seconds, hold_forever| Waypoint { position, yaw: 0.0, speed: 1.0, hold_seconds, hold_forever };
    [
        waypoint([4.0, 0.0, -2.0], 2.0, false),
        waypoint([4.0, 4.0, -2.0], 0.0, true),
        waypoint([0.0, 4.0, -2.0], 0.0, false),
    ]
}

/// A route and the vehicle that follows it.
#[derive(Clone)]
struct Flight {
    route: Route,
    settings: RouteSettings,
    step: u32,
    /// On the ground at the origin, until it is sent somewhere; then exactly where it was sent.
    vehicle: Motion,
    /// What was sent for each estimate, in order.
    log: Vec<Option<(Trajectory, Navigation)>>,
}

impl Flight {
    /// Told `action` from the start, with the mission heard before the first estimate, at 0 s.
    fn new(action: Action) -> Self {
        let settings = RouteSettings { action, ..settings() };
        let mut route = Route::new(settings).unwrap();
        route.hear(&waypoints(), Mission { revision: 1, repeat: false }).unwrap();
        let mut flight = Self { route, settings, step: 0, vehicle: Motion::ORIGIN, log: Vec::new() };
        flight.estimate();
        flight
    }

    fn time(&self) -> f64 {
        f64::from(self.step) * DT
    }

    fn estimate(&mut self) {
        self.vehicle.time = self.time();
        let sent = self.route.step(&self.vehicle).unwrap();
        if let Some((trajectory, _)) = sent {
            (self.vehicle.position, self.vehicle.velocity) = (trajectory.position, trajectory.velocity);
        }
        self.log.push(sent);
    }

    /// Estimates up to `time`.
    fn run_to(mut self, time: f64) -> Self {
        while self.time() < time {
            self.step += 1;
            self.estimate();
        }
        self
    }

    /// One more estimate.
    fn next(self) -> Self {
        let time = self.time() + DT;
        self.run_to(time)
    }

    fn tell(mut self, action: Action) -> Self {
        self.settings.action = action;
        self.route.set(self.settings).unwrap();
        self
    }

    /// What it last sent.
    fn sent(&self) -> Option<(Trajectory, Navigation)> {
        self.log.last().copied().flatten()
    }

    /// Its phase and waypoint, as it last sent them.
    fn now(&self) -> Option<(u32, i32)> {
        self.sent().map(|(_, navigation)| (navigation.phase, navigation.waypoint))
    }

    fn position(&self) -> [f64; 3] {
        self.sent().expect("it is sending").0.position
    }
}

/// Mid-climb, 1.12 m up at 0.99 m/s.
fn taking_off() -> Flight {
    Flight::new(Action::Fly).run_to(2.0)
}

fn takeoff_holding() -> Flight {
    Flight::new(Action::Fly).run_to(4.0)
}

fn flying() -> Flight {
    Flight::new(Action::Fly).run_to(8.0)
}

fn holding_at_a_waypoint() -> Flight {
    Flight::new(Action::Fly).run_to(13.0)
}

fn holding_for_ever() -> Flight {
    Flight::new(Action::Fly).run_to(23.0)
}

fn held() -> Flight {
    flying().tell(Action::Hold).run_to(10.0)
}

fn returning() -> Flight {
    flying().tell(Action::Return).run_to(9.0)
}

fn returned() -> Flight {
    flying().tell(Action::Return).run_to(14.0)
}

fn landing() -> Flight {
    flying().tell(Action::Land).run_to(9.0)
}

fn landed() -> Flight {
    flying().tell(Action::Land).run_to(14.0)
}

const HOLDING: Option<(u32, i32)> = Some((phases::HOLDING, -1));
const RETURNING: Option<(u32, i32)> = Some((phases::RETURNING, -1));
const LANDING: Option<(u32, i32)> = Some((phases::LANDING, -1));
const TAKING_OFF: Option<(u32, i32)> = Some((phases::TAKING_OFF, -1));

fn flying_to(waypoint: i32) -> Option<(u32, i32)> {
    Some((phases::FLYING, waypoint))
}

fn holding_at(waypoint: i32) -> Option<(u32, i32)> {
    Some((phases::HOLDING, waypoint))
}

/// Told nothing, or told `action`: the same from here to `until`.
fn changes_nothing(situation: fn() -> Flight, action: Action, until: f64) {
    let told = situation().tell(action).run_to(until);
    assert_eq!(told.log, situation().run_to(until).log, "{action:?}");
}

/// Told `action` and then `other` from here, the same from here to `until`.
fn same_as(situation: fn() -> Flight, action: Action, other: Action, until: f64) {
    let told = situation().tell(action).run_to(until);
    assert_eq!(told.log, situation().tell(other).run_to(until).log, "{action:?}");
}

/// It stays where it is, at rest, from `from` to `until`.
fn stays(flight: Flight, from: f64, until: f64) -> [f64; 3] {
    let there = flight.run_to(from);
    let (here, _) = there.sent().unwrap();
    let later = there.run_to(until);
    let (still, _) = later.sent().unwrap();
    assert_eq!((still.position, still.velocity, still.yaw), (here.position, [0.0; 3], here.yaw));
    here.position
}

/// It lands, says so once, and then sends nothing.
fn lands(flight: Flight, until: f64) {
    let flight = flight.run_to(until);
    let landed = flight.log.iter().position(|sent| sent.is_some_and(|(_, n)| n.phase == phases::LANDED));
    let landed = landed.expect("it landed");
    assert_eq!(flight.log[landed].unwrap().0.position[2], 0.0);
    assert!(flight.log[landed + 1..].iter().all(Option::is_none));
}

#[test]
fn while_taking_off() {
    changes_nothing(taking_off, Action::Fly, 30.0);
    changes_nothing(taking_off, Action::GoOn, 30.0);
    // Held a little above where it was, braked: and it does not go on when the takeoff would have.
    let hold = taking_off().tell(Action::Hold).next();
    assert_eq!(hold.now(), HOLDING);
    let here = stays(hold, 3.0, 10.0);
    assert!(here[2] < -1.12 && here[2] > -1.25, "{here:?}");
    // Returning to above where it started, which is where it is: it holds once braked.
    let back = taking_off().tell(Action::Return).next();
    assert_eq!(back.now(), RETURNING);
    let back = back.run_to(3.0);
    assert_eq!(back.now(), HOLDING);
    assert_eq!(stays(back, 3.0, 10.0)[..2], [0.0, 0.0]);
    let down = taking_off().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 10.0);
}

#[test]
fn while_holding_at_the_height_it_took_off_to() {
    changes_nothing(takeoff_holding, Action::Fly, 30.0);
    let hold = takeoff_holding().tell(Action::Hold).next();
    assert_eq!(hold.now(), HOLDING);
    assert_eq!(stays(hold, 4.5, 20.0), [0.0, 0.0, -2.0]);
    // On at once to the first waypoint: its leg began at 4 s, and ends at 11.5 s, not 12.25 s.
    let on = takeoff_holding().tell(Action::GoOn).next();
    assert_eq!(on.now(), flying_to(0));
    let on = on.run_to(11.5);
    assert_eq!((on.now(), on.position()), (holding_at(0), [4.0, 0.0, -2.0]));
    // It is above where it started: returning takes it nowhere, and it holds.
    let back = takeoff_holding().tell(Action::Return).next();
    assert_eq!(back.now(), HOLDING);
    assert_eq!(stays(back, 4.5, 20.0), [0.0, 0.0, -2.0]);
    let down = takeoff_holding().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 15.0);
}

#[test]
fn while_flying() {
    changes_nothing(flying, Action::Fly, 30.0);
    changes_nothing(flying, Action::GoOn, 30.0);
    let hold = flying().tell(Action::Hold).next();
    assert_eq!(hold.now(), HOLDING);
    let here = stays(hold, 9.0, 30.0);
    assert!((here[0] - 1.576).abs() < 1e-3 && here[1..] == [0.0, -2.0], "{here:?}");
    let back = flying().tell(Action::Return).next();
    assert_eq!(back.now(), RETURNING);
    let back = back.run_to(12.0);
    assert_eq!((back.now(), back.position()), (HOLDING, [0.0, 0.0, -2.0]));
    let down = flying().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 14.0);
}

#[test]
fn while_holding_at_a_waypoint_for_its_time() {
    changes_nothing(holding_at_a_waypoint, Action::Fly, 30.0);
    // It holds past when it would have gone on.
    let hold = holding_at_a_waypoint().tell(Action::Hold).next();
    assert_eq!(hold.now(), HOLDING);
    assert_eq!(stays(hold, 13.5, 20.0), [4.0, 0.0, -2.0]);
    // On at once: its leg to the next began at 13 s and ends at 20.5 s, not 21.75 s.
    let on = holding_at_a_waypoint().tell(Action::GoOn).next();
    assert_eq!(on.now(), flying_to(1));
    let on = on.run_to(20.5);
    assert_eq!((on.now(), on.position()), (holding_at(1), [4.0, 4.0, -2.0]));
    let back = holding_at_a_waypoint().tell(Action::Return).next();
    assert_eq!(back.now(), RETURNING);
    let back = back.run_to(21.0);
    assert_eq!((back.now(), back.position()), (HOLDING, [0.0, 0.0, -2.0]));
    let down = holding_at_a_waypoint().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 20.0);
}

#[test]
fn while_holding_at_a_waypoint_until_told_to_go_on() {
    changes_nothing(holding_for_ever, Action::Fly, 40.0);
    let hold = holding_for_ever().tell(Action::Hold).next();
    assert_eq!(hold.now(), HOLDING);
    assert_eq!(stays(hold, 23.5, 40.0), [4.0, 4.0, -2.0]);
    let on = holding_for_ever().tell(Action::GoOn).next();
    assert_eq!(on.now(), flying_to(2));
    let on = on.run_to(31.0);
    assert_eq!((on.now(), on.position()), (holding_at(2), [0.0, 4.0, -2.0]));
    // At the last, which does not repeat, there is nothing to go on to.
    let again = on.clone().tell(Action::GoOn).run_to(40.0);
    assert_eq!(again.log, on.run_to(40.0).log);
    let back = holding_for_ever().tell(Action::Return).next();
    assert_eq!(back.now(), RETURNING);
    let back = back.run_to(35.0);
    assert_eq!((back.now(), back.position()), (HOLDING, [0.0, 0.0, -2.0]));
    let down = holding_for_ever().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 30.0);
}

#[test]
fn while_held() {
    changes_nothing(held, Action::Hold, 30.0);
    // On to the waypoint it was flying to, 2.42 m on, 4.55 s from 10 s; its hold; the next.
    let on = held().tell(Action::Fly).next();
    assert_eq!(on.now(), flying_to(0));
    let on = on.run_to(14.0);
    assert_eq!(on.now(), flying_to(0));
    let on = on.run_to(15.0);
    assert_eq!((on.now(), on.position()), (holding_at(0), [4.0, 0.0, -2.0]));
    assert_eq!(on.run_to(17.0).now(), flying_to(1));
    same_as(held, Action::GoOn, Action::Fly, 30.0);
    let back = held().tell(Action::Return).next();
    assert_eq!(back.now(), RETURNING);
    assert_eq!(back.run_to(14.0).position(), [0.0, 0.0, -2.0]);
    let down = held().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 16.0);
}

#[test]
fn while_returning() {
    changes_nothing(returning, Action::Return, 30.0);
    // Braked 1.31 m along, 2.69 m from the waypoint: there at 14.2 s, and on at 16.2 s.
    let on = returning().tell(Action::Fly).next();
    assert_eq!(on.now(), flying_to(0));
    assert_eq!(on.run_to(15.0).now(), holding_at(0));
    same_as(returning, Action::GoOn, Action::Fly, 30.0);
    let hold = returning().tell(Action::Hold).next();
    assert_eq!(hold.now(), HOLDING);
    let here = stays(hold, 10.0, 30.0);
    assert!(here[0] > 0.0 && here[0] < 1.6, "{here:?}");
    let down = returning().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 16.0);
}

#[test]
fn while_holding_above_where_it_started() {
    changes_nothing(returned, Action::Return, 30.0);
    // Held where it holds already: what it sends does not change.
    let hold = returned().tell(Action::Hold).run_to(30.0);
    assert_eq!(hold.log, returned().run_to(30.0).log);
    let on = returned().tell(Action::Fly).next();
    assert_eq!(on.now(), flying_to(0));
    // 4 m from 14 s: there at 21.5 s.
    assert_eq!(on.run_to(21.5).now(), holding_at(0));
    same_as(returned, Action::GoOn, Action::Fly, 30.0);
    let down = returned().tell(Action::Land).next();
    assert_eq!(down.now(), LANDING);
    lands(down, 20.0);
}

#[test]
fn while_landing() {
    changes_nothing(landing, Action::Land, 30.0);
    // In the air, it brakes and flies on to its waypoint.
    // Braked 1.82 m up, 2.43 m from the waypoint: there at 13.6 s, and on at 15.6 s.
    let on = landing().tell(Action::Fly).next();
    assert_eq!(on.now(), flying_to(0));
    assert_eq!(on.run_to(15.0).now(), holding_at(0));
    same_as(landing, Action::GoOn, Action::Fly, 30.0);
    let hold = landing().tell(Action::Hold).next();
    assert_eq!(hold.now(), HOLDING);
    let here = stays(hold, 10.0, 30.0);
    assert!(here[2] < -0.2, "{here:?}");
    let back = landing().tell(Action::Return).next();
    assert_eq!(back.now(), RETURNING);
    assert_eq!(back.run_to(14.0).now(), HOLDING);
    // On the ground, not yet landed, it takes off again first.
    let touching = flying().tell(Action::Land).run_to(11.75);
    assert_eq!(touching.now(), LANDING);
    assert!(touching.position()[2] > -0.2);
    let again = touching.tell(Action::Fly).next();
    assert_eq!(again.now(), TAKING_OFF);
}

#[test]
fn once_landed() {
    assert_eq!(landed().now(), None);
    for action in [Action::Land, Action::Hold, Action::Return] {
        let told = landed().tell(action).run_to(30.0);
        assert!(told.log[landed().log.len()..].iter().all(Option::is_none), "{action:?}");
    }
    // Told to fly, it takes off from where it landed, and then flies on to its waypoint: 3.75 s
    // up from 14.0625 s and a second held.
    let on = landed().tell(Action::Fly).next();
    assert_eq!(on.now(), TAKING_OFF);
    assert_eq!(on.position(), landed().vehicle.position);
    assert_eq!(on.run_to(19.0).now(), flying_to(0));
    same_as(landed, Action::GoOn, Action::Fly, 30.0);
}

#[test]
fn before_it_was_told_to_fly() {
    // Told to hold from the start, it keeps the mission it hears and waits, silent.
    let waiting = || Flight::new(Action::Hold).run_to(1.0);
    assert!(waiting().log.iter().all(Option::is_none));
    for action in [Action::Return, Action::Land] {
        assert!(waiting().tell(action).run_to(5.0).log.iter().all(Option::is_none), "{action:?}");
    }
    let on = waiting().tell(Action::Fly).next();
    assert_eq!(on.now(), TAKING_OFF);
    same_as(waiting, Action::GoOn, Action::Fly, 10.0);
}

#[test]
fn a_new_mission_while_taking_off_is_flown_once_it_has_taken_off() {
    let other =
        [Waypoint { position: [0.0, -4.0, -2.0], yaw: 0.0, speed: 1.0, hold_seconds: 0.0, hold_forever: false }];
    let mut flight = taking_off();
    flight.route.hear(&other, Mission { revision: 2, repeat: false }).unwrap();
    let flight = flight.run_to(4.0);
    assert_eq!(flight.now(), Some((phases::TAKEOFF_HOLDING, -1)));
    let flight = flight.run_to(5.0);
    assert_eq!(flight.now(), flying_to(0));
    assert_eq!(flight.run_to(13.0).position(), [0.0, -4.0, -2.0]);
}

#[test]
fn a_new_mission_while_held_is_kept_until_told_to_fly() {
    let other =
        [Waypoint { position: [0.0, -4.0, -2.0], yaw: 0.0, speed: 1.0, hold_seconds: 0.0, hold_forever: false }];
    let mut flight = held();
    flight.route.hear(&other, Mission { revision: 2, repeat: false }).unwrap();
    let flight = flight.run_to(12.0);
    assert_eq!(flight.now(), HOLDING);
    let flight = flight.tell(Action::Fly).next();
    assert_eq!(flight.now(), flying_to(0));
    assert_eq!(flight.run_to(30.0).position(), [0.0, -4.0, -2.0]);
}
