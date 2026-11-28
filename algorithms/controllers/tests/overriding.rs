//! A pilot over a mission: the mission's commands fly the vehicle until a stick is moved, the
//! pilot's while one is and for a while after, and then the mission's again. A step at a time
//! first, and then flying the reference vehicle with the cascade at 400 Hz.
//!
//! The commander here has numbers that are easy: a dead zone of 0.1, at most 2 m/s over the
//! ground, 1.5 m/s up, 0.5 m/s down and 0.8 rad/s of yaw rate, a controller and a mission
//! believed for a quarter of a second, and the mission flying again half a second after the
//! sticks were let go. Estimates are a sixteenth of a second apart, from 1 s.
use glam::{DMat3, DQuat, DVec3};
use serde_json::json;
use triq_algorithm_controllers::{Cascade, CascadeSettings, Override, OverrideSettings, Pilot, PilotSettings};
use triq_message_types::{ControlCommand, Motion, Wrench, XboxState, modes};
use triq_models::multirotor::{self, Command, Settings, State};
use triq_models::{Actuation, rigid};

const FULL: i16 = 32767;
const LEAST: i16 = -32768;

fn settings() -> OverrideSettings {
    OverrideSettings {
        deadzone: 0.1,
        max_speed: 2.0,
        max_climb: 1.5,
        max_descent: 0.5,
        max_yaw_rate: 0.8,
        timeout: 0.25,
        resume_after: 0.5,
    }
}

/// A controller that is there, with every stick and trigger at rest.
fn pad() -> XboxState {
    XboxState { connected: true, ..XboxState::default() }
}

fn forward() -> XboxState {
    XboxState { left_y: LEAST, ..pad() }
}

/// Level and still at `position`, facing north, at the `n`th estimate.
fn placed(n: u32, position: [f64; 3]) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, position, ..Motion::ORIGIN }
}

/// 7 m up over the origin.
fn at(n: u32) -> Motion {
    placed(n, [0.0, 0.0, -7.0])
}

/// What the mission says for the `n`th estimate: a place to be at, 10 m north.
fn mission(n: u32) -> ControlCommand {
    ControlCommand { time: at(n).time, mode: modes::POSITION_YAW, values: [10.0, 0.0, -7.0, 0.0], valid: true }
}

/// The pilot's command for the `n`th estimate.
fn pilots(n: u32, values: [f64; 4]) -> ControlCommand {
    ControlCommand { time: at(n).time, mode: modes::VELOCITY_ALTITUDE_YAW_RATE, values, valid: true }
}

const HOLD: [f64; 4] = [0.0, 0.0, -7.0, 0.0];
const FORWARD: [f64; 4] = [2.0, 0.0, -7.0, 0.0];

/// What comes of the `n`th estimate and of the mission's command for it: the pilot's command,
/// if the pilot has the vehicle, and the mission's, if it is passed on.
fn step(flown: &mut Override, n: u32) -> (Option<ControlCommand>, Option<ControlCommand>) {
    (flown.answer(&at(n)).unwrap(), flown.told(mission(n)))
}

const MISSION: fn(u32) -> (Option<ControlCommand>, Option<ControlCommand>) = |n| (None, Some(mission(n)));

#[test]
fn until_a_stick_is_moved_the_missions_commands_are_passed_on() {
    let mut flown = Override::new(settings()).unwrap();
    // No controller was heard: every command of the mission is passed on as it is, and no
    // estimate is answered.
    assert_eq!(step(&mut flown, 0), MISSION(0));
    // Nor with a controller that is there, at rest; nor with one moved less than its dead zone.
    flown.hear(pad());
    assert_eq!(step(&mut flown, 1), MISSION(1));
    flown.hear(XboxState { left_x: 3000, right_x: -3000, right_trigger: 3000, ..pad() });
    assert_eq!(step(&mut flown, 2), MISSION(2));
    // A mission that says there is nothing to hold, as one that has landed does, is passed on
    // too: the controller lets go, as it would have.
    let landed = ControlCommand { valid: false, ..mission(3) };
    assert_eq!(flown.told(landed), Some(landed));
    assert!(!flown.piloted());
}

#[test]
fn a_stick_or_a_trigger_out_of_its_dead_zone_takes_the_vehicle() {
    // Each of what the commander reads takes it: the left stick, the right stick across, and
    // either trigger. From then on the estimates are answered, and the mission is not passed on.
    for (state, values) in [
        (forward(), FORWARD),
        (XboxState { left_x: FULL, ..pad() }, [0.0, 2.0, -7.0, 0.0]),
        (XboxState { right_x: LEAST, ..pad() }, [0.0, 0.0, -7.0, -0.8]),
        (XboxState { right_trigger: FULL, ..pad() }, HOLD),
        (XboxState { left_trigger: FULL, ..pad() }, HOLD),
    ] {
        let mut flown = Override::new(settings()).unwrap();
        flown.hear(pad());
        assert_eq!(step(&mut flown, 0), MISSION(0));
        flown.hear(state);
        assert_eq!(step(&mut flown, 1), (Some(pilots(1, values)), None), "{state:?}");
        assert!(flown.piloted());
    }
    // What the commander reads as nothing does not: the right stick's up and down, and both
    // triggers as far as each other.
    for state in [XboxState { right_y: FULL, ..pad() }, XboxState { left_trigger: FULL, right_trigger: FULL, ..pad() }]
    {
        let mut flown = Override::new(settings()).unwrap();
        flown.hear(state);
        assert_eq!(step(&mut flown, 0), MISSION(0), "{state:?}");
    }
    // Nor does a controller that says it is not connected, whatever its sticks say.
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(XboxState { connected: false, ..forward() });
    assert_eq!(step(&mut flown, 0), MISSION(0));
}

#[test]
fn taken_over_the_vehicle_is_held_where_it_is_then() {
    // The mission flies it from over the origin, 7 m up, to 5 m north and 3 m east, 10 m up,
    // with a controller there and at rest all the while.
    let there = [5.0, 3.0, -10.0];
    let flight: Vec<Motion> = (0..4).map(at).chain((4..8).map(|n| placed(n, there))).collect();
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(pad());
    for motion in &flight {
        assert_eq!(flown.answer(motion).unwrap(), None);
    }
    // The right stick turns it, and nothing else is asked: it is held where it is, at the
    // height it is at.
    let turning = XboxState { right_x: FULL, ..pad() };
    flown.hear(turning);
    assert_eq!(flown.answer(&placed(8, there)).unwrap().expect("the pilot's").values, [0.0, 0.0, -10.0, 0.8]);

    // A velocity commander by itself, answering all the while with nothing hearing but a
    // switch that passed the mission on, would hold what it took when its estimates began: the
    // height of then, and the place it stopped at then. That is why the two are one node.
    let mut alone = Pilot::new(settings().pilot()).unwrap();
    alone.hear(pad());
    flight.iter().for_each(|motion| _ = alone.answer(motion).unwrap());
    alone.hear(turning);
    let [north, east, down, _] = alone.answer(&placed(8, there)).unwrap().unwrap().values;
    assert!(north < -1.0 && east < -1.0 && down == -7.0, "back to the origin and down: {north}, {east}, {down}");
}

#[test]
fn let_go_the_pilot_stops_it_and_then_the_mission_has_it_again() {
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(forward());
    assert_eq!(step(&mut flown, 0), (Some(pilots(0, FORWARD)), None));
    // Let go: for half a second of the estimates' time it is the pilot's still, who stops it
    // where it is. A vehicle that is still is asked for nothing.
    flown.hear(pad());
    for n in 1..=8 {
        assert_eq!(step(&mut flown, n), (Some(pilots(n, HOLD)), None), "at {n}/16 s");
    }
    // Then the mission's commands are passed on again, and the estimates are not answered.
    for n in 9..=12 {
        assert_eq!(step(&mut flown, n), MISSION(n), "at {n}/16 s");
    }
    assert!(!flown.piloted());
}

#[test]
fn a_stick_moved_again_before_then_keeps_the_vehicle_the_pilots() {
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(forward());
    assert_eq!(step(&mut flown, 0), (Some(pilots(0, FORWARD)), None));
    flown.hear(pad());
    (1..=5).for_each(|n| assert_eq!(step(&mut flown, n).1, None));
    // Three eighths of a second after it was let go, a touch of the stick: half a second from
    // then, not from the first time.
    flown.hear(forward());
    assert_eq!(step(&mut flown, 6), (Some(pilots(6, FORWARD)), None));
    flown.hear(pad());
    for n in 7..=14 {
        assert_eq!(step(&mut flown, n), (Some(pilots(n, HOLD)), None), "at {n}/16 s");
    }
    assert_eq!(step(&mut flown, 15), MISSION(15));
}

#[test]
fn a_controller_that_is_lost_is_a_stick_let_go() {
    // Heard once, pushed forward, and never again: believed for a quarter of a second, as the
    // commander believes it. The pilot's stop follows for half a second, and then the mission.
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(forward());
    for n in 0..=4 {
        assert_eq!(step(&mut flown, n), (Some(pilots(n, FORWARD)), None), "at {n}/16 s");
    }
    for n in 5..=12 {
        assert_eq!(step(&mut flown, n), (Some(pilots(n, HOLD)), None), "at {n}/16 s");
    }
    assert_eq!(step(&mut flown, 13), MISSION(13));
    // And so is one that says it was unplugged.
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(forward());
    assert_eq!(step(&mut flown, 0), (Some(pilots(0, FORWARD)), None));
    flown.hear(XboxState::default());
    for n in 1..=8 {
        assert_eq!(step(&mut flown, n), (Some(pilots(n, HOLD)), None), "at {n}/16 s");
    }
    assert_eq!(step(&mut flown, 9), MISSION(9));
}

#[test]
fn a_mission_with_nothing_to_hold_is_not_given_a_vehicle_the_pilot_flew() {
    // The mission has landed, and says so: that is passed on, and the rotors are let go of.
    let landed = |n: u32| ControlCommand { valid: false, ..mission(n) };
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(pad());
    assert_eq!((flown.answer(&at(0)).unwrap(), flown.told(landed(0))), (None, Some(landed(0))));
    // The pilot takes it up with the right trigger, and lets go. Given back to that mission,
    // it would be let go of in the air: it stays the pilot's, held where it is, however long.
    flown.hear(XboxState { right_trigger: FULL, ..pad() });
    assert_eq!((flown.answer(&at(1)).unwrap(), flown.told(landed(1))), (Some(pilots(1, HOLD)), None));
    flown.hear(pad());
    for n in 2..=40 {
        assert_eq!((flown.answer(&at(n)).unwrap(), flown.told(landed(n))), (Some(pilots(n, HOLD)), None), "{n}");
    }
    // The mission is told to fly again, and has something to hold: from the next estimate on
    // the vehicle is its own.
    assert_eq!(flown.told(mission(40)), None);
    assert_eq!(step(&mut flown, 41), MISSION(41));

    // Nor is it given to a mission that has gone quiet: one whose newest command is older than
    // a quarter of a second of the estimates' time.
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(forward());
    assert_eq!(step(&mut flown, 0), (Some(pilots(0, FORWARD)), None));
    flown.hear(pad());
    for n in 1..=40 {
        assert_eq!(flown.answer(&at(n)).unwrap(), Some(pilots(n, HOLD)), "at {n}/16 s");
    }
    assert_eq!(flown.told(mission(40)), None);
    assert_eq!(step(&mut flown, 41), MISSION(41));
}

#[test]
fn heard_by_nothing_the_pilot_holds_nothing() {
    // As the commander: what it holds, it holds while its commands are heard. Carried 3 m up by
    // something else meanwhile, it holds the vehicle where it is when it is heard again.
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(XboxState { right_x: FULL, ..pad() });
    assert_eq!(flown.answer(&at(0)).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.8]);
    flown.unheard();
    assert_eq!(flown.answer(&placed(1, [0.0, 0.0, -10.0])).unwrap().unwrap().values, [0.0, 0.0, -10.0, 0.8]);
}

#[test]
fn an_estimate_that_is_refused_changes_nothing_and_one_of_the_same_moment_is_passed_over() {
    let mut flown = Override::new(settings()).unwrap();
    flown.hear(forward());
    assert_eq!(step(&mut flown, 0), (Some(pilots(0, FORWARD)), None));
    let refused = flown.answer(&Motion { time: f64::NAN, ..at(1) }).expect_err("no time");
    assert!(refused.contains("time"), "{refused}");
    assert_eq!(flown.answer(&at(0)).unwrap(), None, "the same moment again");
    assert_eq!(step(&mut flown, 1), (Some(pilots(1, FORWARD)), None));
}

#[test]
fn the_defaults_are_the_commanders_and_two_seconds_before_the_mission_flies_again() {
    let (settings, pilot) = (OverrideSettings::default(), PilotSettings::default());
    assert_eq!(settings.pilot(), pilot);
    assert_eq!((settings.timeout, settings.resume_after), (pilot.timeout, 2.0));
    // They arrive as JSON, flat, and what is left out keeps its default.
    let told: OverrideSettings = serde_json::from_value(json!({ "max_speed": 5.0, "resume_after": 0.0 })).unwrap();
    assert_eq!(told, OverrideSettings { max_speed: 5.0, resume_after: 0.0, ..OverrideSettings::default() });
    // Settings that make none are refused by name: the commander's, and its own.
    for (bad, name) in [
        (OverrideSettings { deadzone: 1.0, ..settings.clone() }, "deadzone"),
        (OverrideSettings { timeout: 0.0, ..settings.clone() }, "timeout"),
        (OverrideSettings { resume_after: -1.0, ..settings.clone() }, "resume_after"),
        (OverrideSettings { resume_after: f64::NAN, ..settings.clone() }, "resume_after"),
    ] {
        let reason = Override::new(bad).expect_err("refused");
        assert!(reason.contains(name), "{reason}");
    }
    let unknown = serde_json::from_value::<OverrideSettings>(json!({ "resume_afer": 1.0 })).expect_err("misspelt");
    assert!(unknown.to_string().contains("resume_afer"), "{unknown}");
    // New settings are taken, and refused ones leave what there was.
    let mut flown = Override::new(self::settings()).unwrap();
    assert!(flown.set_settings(OverrideSettings { resume_after: -1.0, ..self::settings() }).is_err());
    flown.set_settings(OverrideSettings { max_speed: 1.0, ..self::settings() }).unwrap();
    flown.hear(forward());
    assert_eq!(flown.answer(&at(0)).unwrap().unwrap().values, [1.0, 0.0, -7.0, 0.0]);
}

// Flying the reference vehicle, 3.5 kg, with the cascade on its defaults and the pilot on the
// commander's: 3 m/s at most, and the mission flying again two seconds after the sticks are let go.

const DT: f64 = 1.0 / 400.0;
const GRAVITY: f64 = 9.81;

/// The reference vehicle: a multirotor of `triq-models` on its free rigid body, hovering.
struct Vehicle {
    settings: Settings,
    state: State,
    body: triq_models::Motion,
    mass: f64,
    inertia: DMat3,
}

impl Vehicle {
    /// Hovering level at `position`, facing north, its rotors turning at the speed that makes
    /// its weight.
    fn hovering(position: [f64; 3]) -> Self {
        let settings = Settings::default();
        let blueprint = multirotor::blueprint(&settings).unwrap();
        let mut state = State::new(&settings).unwrap();
        let speed = (blueprint.mass * GRAVITY / settings.rotors.len() as f64 / settings.thrust_constant).sqrt();
        state.speeds.iter_mut().for_each(|each| *each = speed);
        let body = triq_models::Motion {
            position: DVec3::from_array(position),
            velocity: DVec3::ZERO,
            attitude: DQuat::IDENTITY,
            rates: DVec3::ZERO,
            specific_force: DVec3::ZERO,
        };
        Self { settings, state, body, mass: blueprint.mass, inertia: blueprint.inertia }
    }

    fn motion(&self, time: f64) -> Motion {
        let body = &self.body;
        Motion {
            time,
            position: body.position.to_array(),
            velocity: body.velocity.to_array(),
            attitude: body.attitude.to_array(),
            rates: body.rates.to_array(),
            specific_force: body.specific_force.to_array(),
        }
    }

    /// `DT` on, the rotors asked for `wrench`.
    fn step(&mut self, wrench: &Wrench) {
        let asked =
            triq_models::Wrench { force: DVec3::from_array(wrench.force), torque: DVec3::from_array(wrench.torque) };
        let command = Command { wrench: Some(asked), rotors: None };
        let Actuation::Wrench(made) = multirotor::step(&self.settings, &mut self.state, &self.body, &command, DT)
        else {
            unreachable!("a multirotor is pushed")
        };
        self.body = rigid::step(self.mass, self.inertia, &self.body, &made, GRAVITY * DVec3::Z, DT);
    }
}

#[test]
fn a_mission_is_flown_the_pilot_takes_the_vehicle_away_and_lets_go_and_the_mission_brings_it_back() {
    // The mission holds the vehicle 10 m up over the origin. From 2 s to 5 s the left stick is
    // all the way forward, and then let go.
    let home = [0.0, 0.0, -10.0];
    let hand = |time: f64| if (2.0..5.0).contains(&time) { forward() } else { pad() };
    let (mut vehicle, mut flown) = (Vehicle::hovering(home), Override::new(OverrideSettings::default()).unwrap());
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    // Each moment: its time, whose the vehicle was, and where it was.
    let mut flight: Vec<(f64, bool, DVec3)> = Vec::new();
    // What the cascade was told last: it flies on that until it is told something else.
    let mut newest = None;
    for n in 0..(40.0 / DT) as usize {
        let time = n as f64 * DT;
        let motion = vehicle.motion(time);
        flown.hear(hand(time));
        // The pilot answers the estimate, if the vehicle is the pilot's; and the mission's
        // command for it, a place to be at, is passed on if it is the mission's.
        let said =
            ControlCommand { time, mode: modes::POSITION_YAW, values: [home[0], home[1], home[2], 0.0], valid: true };
        let piloted = flown.answer(&motion).unwrap();
        newest = piloted.or(flown.told(said)).or(newest);
        flight.push((time, flown.piloted(), vehicle.body.position));
        let command = newest.expect("the mission flies it from the first");
        vehicle.step(&cascade.step(&motion, &command, DT).unwrap());
    }
    let from_home = |position: &DVec3| (*position - DVec3::from_array(home)).length();
    let during = |since: f64, until: f64| flight.iter().filter(move |(time, ..)| (since..until).contains(time));
    // Until a stick is moved the mission has it, and holds it at home.
    assert!(during(0.0, 2.0).all(|(_, piloted, position)| !piloted && from_home(position) < 0.05));
    // While the stick is forward, and for two seconds after, it is the pilot's: it goes north,
    // and is stopped.
    assert!(during(2.0, 7.0).all(|(_, piloted, _)| *piloted), "the pilot has it from 2 s to 7 s");
    let (let_go, given_back) = (during(5.0, 5.1).next().unwrap().2, during(7.0, 7.1).next().unwrap().2);
    assert!(let_go.x > 2.0 && given_back.x > let_go.x, "{let_go} when let go, {given_back} when given back");
    // Then the mission has it again, and brings it home.
    assert!(during(7.01, 40.0).all(|(_, piloted, _)| !piloted), "the mission has it from 7 s on");
    // It comes back as the cascade flies a place 6 m away: over it by 0.7 m at 15 s, and then
    // slowly onto it as its velocity loops unlearn what they held, 0.58 m off at 20 s and 0.21 m
    // at 40 s. Flown: 3.78 m north when let go, 6.21 m when given back.
    let farthest = |since: f64| during(since, 40.0).map(|(_, _, position)| from_home(position)).fold(0.0, f64::max);
    assert!(farthest(13.0) < 1.0 && farthest(39.0) < 0.3, "{} m, {} m from home", farthest(13.0), farthest(39.0));
    // And all the while it kept its height to within half a metre.
    let off = flight.iter().map(|(_, _, position)| (position.z - home[2]).abs()).fold(0.0, f64::max);
    assert!(off < 0.5, "{off} m off its height");
}
