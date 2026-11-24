//! The velocity commander: a game controller, read as the Bevy rig reads it, turned into the
//! velocity, height and yaw rate the cascade flies, a step at a time; and then flying the
//! reference vehicle with the cascade at 400 Hz.
//!
//! Most tests here fly a commander whose numbers are easy: a dead zone of 0.1, and at most
//! 2 m/s over the ground, 1.5 m/s up, 0.5 m/s down and 0.8 rad/s of yaw rate. A stick all the
//! way is 32767 one way and −32768 the other, which are both 1 once read.
//!
//! Let go of the left stick, it asks for 3 per second times how far the place it stops at is
//! from where the vehicle will be a second on, at the velocity it has. The place is taken where
//! that asks for the velocity the vehicle has: 1/3 s + 1 s of it on.
use glam::{DMat3, DQuat, DVec2, DVec3};
use serde_json::json;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};
use triq_algorithm_controllers::{Cascade, CascadeSettings, Pilot, PilotSettings};
use triq_message_types::{ControlCommand, Motion, Wrench, XboxState, modes};
use triq_models::multirotor::{self, Command, Settings, State};
use triq_models::{Actuation, rigid};

const FULL: i16 = 32767;
const LEAST: i16 = -32768;

fn settings() -> PilotSettings {
    PilotSettings { deadzone: 0.1, max_speed: 2.0, max_climb: 1.5, max_descent: 0.5, max_yaw_rate: 0.8, timeout: 0.25 }
}

/// A controller that is there, with every stick and trigger at rest.
fn pad() -> XboxState {
    XboxState { connected: true, ..XboxState::default() }
}

/// Level and still at `down`, facing `yaw`, at `time`.
fn facing(yaw: f64, down: f64, time: f64) -> Motion {
    Motion { time, position: [3.0, -4.0, down], attitude: DQuat::from_rotation_z(yaw).to_array(), ..Motion::ORIGIN }
}

/// What a new commander, having heard `state`, asks of the cascade for `motion`: north and east
/// velocity, down, and yaw rate.
fn asked(settings: PilotSettings, state: XboxState, motion: &Motion) -> [f64; 4] {
    let mut pilot = Pilot::new(settings).unwrap();
    pilot.hear(state);
    let command = pilot.answer(motion).unwrap().expect("an estimate is answered");
    assert_eq!((command.time, command.mode, command.valid), (motion.time, modes::VELOCITY_ALTITUDE_YAW_RATE, true));
    command.values
}

fn assert_near(actual: [f64; 4], expected: [f64; 4], within: f64) {
    let off = actual.iter().zip(expected).map(|(a, e)| (a - e).abs()).fold(0.0, f64::max);
    assert!(off <= within, "{actual:?}, not {expected:?}");
}

/// A stick or trigger at `raw`, as a share of the way from the dead zone to the end: what is left
/// past `deadzone`, rescaled to run from 0 to 1.
fn past(raw: i16, deadzone: f64) -> f64 {
    (f64::from(raw) / 32767.0 - deadzone) / (1.0 - deadzone)
}

#[test]
fn the_left_stick_flies_it_forward_and_to_its_right_at_any_heading() {
    // Facing ψ, forward is (cos ψ, sin ψ) north and east and its right (−sin ψ, cos ψ). Up on a
    // stick is a negative value, and means forward, as on the rig.
    for yaw in [0.0, 1.0, FRAC_PI_2, -2.5, PI] {
        let (sin, cos) = f64::sin_cos(yaw);
        for (left_x, left_y, forward, right) in
            [(0, LEAST, 1.0, 0.0), (0, FULL, -1.0, 0.0), (FULL, 0, 0.0, 1.0), (LEAST, 0, 0.0, -1.0)]
        {
            let values = asked(settings(), XboxState { left_x, left_y, ..pad() }, &facing(yaw, -7.0, 2.0));
            let north = 2.0 * (cos * forward - sin * right);
            let east = 2.0 * (sin * forward + cos * right);
            assert_near(values, [north, east, -7.0, 0.0], 1e-12);
        }
    }
    // Facing east, forward is east and its right is south.
    let east = facing(FRAC_PI_2, -7.0, 2.0);
    assert_near(asked(settings(), XboxState { left_y: LEAST, ..pad() }, &east), [0.0, 2.0, -7.0, 0.0], 1e-12);
    assert_near(asked(settings(), XboxState { left_x: FULL, ..pad() }, &east), [-2.0, 0.0, -7.0, 0.0], 1e-12);
}

#[test]
fn the_right_stick_turns_it_right_and_left_and_its_up_and_down_do_nothing() {
    // Positive yaw rate turns to the right, seen from above.
    let here = facing(0.4, -7.0, 2.0);
    assert_eq!(asked(settings(), XboxState { right_x: FULL, ..pad() }, &here), [0.0, 0.0, -7.0, 0.8]);
    assert_eq!(asked(settings(), XboxState { right_x: LEAST, ..pad() }, &here), [0.0, 0.0, -7.0, -0.8]);
    // Up and down tilt the rig; a quadcopter flies level, and they ask for nothing.
    for right_y in [FULL, LEAST] {
        assert_eq!(asked(settings(), XboxState { right_y, ..pad() }, &here), [0.0, 0.0, -7.0, 0.0]);
    }
    // The stick is read as one, as on the rig: pushed across and up at once, it is no longer than
    // 1, and turns at the across part of that.
    let values = asked(settings(), XboxState { right_x: FULL, right_y: LEAST, ..pad() }, &here);
    assert_near(values, [0.0, 0.0, -7.0, 0.8 * FRAC_1_SQRT_2], 1e-12);
}

#[test]
fn the_triggers_move_the_height_it_holds_at_the_rates_they_ask() {
    // Estimates a sixteenth of a second apart. The first is where it starts: the height held is
    // where the vehicle is. Then the right trigger raises that by 1.5 m/s and the left lowers it
    // by 0.5 m/s. The vehicle itself stays at 7 m up all along.
    let at = |n: u32| facing(0.3, -7.0, 1.0 + f64::from(n) / 16.0);
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { right_trigger: FULL, ..pad() });
    let mut heights = Vec::new();
    for n in 0..=4 {
        heights.push(pilot.answer(&at(n)).unwrap().unwrap().values[2]);
    }
    assert_eq!(heights, [-7.0, -7.09375, -7.1875, -7.28125, -7.375]);
    pilot.hear(XboxState { left_trigger: FULL, ..pad() });
    assert_eq!(pilot.answer(&at(5)).unwrap().unwrap().values[2], -7.375 + 0.5 / 16.0);
    // Both at once ask for nothing, as if both were let go: the height held is where the vehicle
    // is.
    pilot.hear(XboxState { left_trigger: FULL, right_trigger: FULL, ..pad() });
    assert_eq!(pilot.answer(&at(6)).unwrap().unwrap().values[2], -7.0);
    // And with the defaults, the right trigger all the way is 2 m/s up and the left 1 m/s down.
    for (state, rate) in
        [(XboxState { right_trigger: FULL, ..pad() }, 2.0), (XboxState { left_trigger: FULL, ..pad() }, -1.0)]
    {
        let mut pilot = Pilot::new(PilotSettings::default()).unwrap();
        pilot.hear(state);
        pilot.answer(&at(0)).unwrap();
        let down = pilot.answer(&at(1)).unwrap().unwrap().values[2];
        assert!((down - (-7.0 - rate / 16.0)).abs() < 1e-12, "{down}");
    }
}

#[test]
fn let_go_of_the_triggers_it_holds_the_height_the_vehicle_is_at_then() {
    // Raised a quarter of a metre ahead of a vehicle that climbs behind it, then let go: what it
    // holds is where the vehicle is when let go, not where the height held had got to, and it
    // stays there while the vehicle goes on past it and comes back.
    let at = |n: u32, down: f64| facing(0.0, down, 1.0 + f64::from(n) / 16.0);
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { right_trigger: FULL, ..pad() });
    for (n, down) in [-7.0, -7.02, -7.06].into_iter().enumerate() {
        pilot.answer(&at(n as u32, down)).unwrap();
    }
    pilot.hear(pad());
    for (n, down) in [(3, -7.1), (4, -7.3), (5, -7.2)] {
        assert_eq!(pilot.answer(&at(n, down)).unwrap().unwrap().values, [0.0, 0.0, -7.1, 0.0]);
    }
}

/// What a new commander, having heard `state`, asks for at its second estimate, a sixteenth of
/// a second after its first, facing north 7 m up: by then the triggers have moved the height.
fn second(state: XboxState) -> [f64; 4] {
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(state);
    pilot.answer(&facing(0.0, -7.0, 2.0)).unwrap();
    pilot.answer(&facing(0.0, -7.0, 2.0625)).unwrap().unwrap().values
}

#[test]
fn inside_the_dead_zone_nothing_moves_and_past_it_the_rest_is_rescaled() {
    // A tenth of the way out is nothing; past it, what is left of the way is rescaled to 0..1.
    // 3276 is 0.09998 of the way, inside; 3277 is 0.10001, just out.
    for state in [
        XboxState { left_x: 3276, ..pad() },
        XboxState { left_y: -3276, ..pad() },
        XboxState { right_x: 3276, ..pad() },
        XboxState { right_trigger: 3276, ..pad() },
        XboxState { left_trigger: 3276, ..pad() },
    ] {
        assert_eq!(second(state), [0.0, 0.0, -7.0, 0.0], "{state:?}");
    }
    let values = second(XboxState { left_x: 3277, ..pad() });
    assert!(values[1] > 0.0 && values[1] < 1e-4, "{values:?}");
    // Half way out, 16384, the share past the dead zone is (16384/32767 − 0.1)/0.9. Facing north,
    // the stick to the right flies east; the right trigger raises the height at 1.5 m/s times it.
    let half = past(16384, 0.1);
    assert_near(second(XboxState { left_x: 16384, ..pad() }), [0.0, 2.0 * half, -7.0, 0.0], 1e-12);
    assert_near(second(XboxState { right_x: 16384, ..pad() }), [0.0, 0.0, -7.0, 0.8 * half], 1e-12);
    let raised = -7.0 - 1.5 * half / 16.0;
    assert_near(second(XboxState { right_trigger: 16384, ..pad() }), [0.0, 0.0, raised, 0.0], 1e-12);
    // The dead zone is round, as on the rig: 3000 each way is 0.092 across and up, inside on
    // either alone, but 0.1295 out together, and it moves along the diagonal, by what is left of
    // that length. Up is read as 3000/32768, as on the rig: the stick's least is −32768.
    let (right, forward) = (3000.0 / 32767.0, 3000.0 / 32768.0);
    let length = f64::hypot(right, forward);
    let share = (length - 0.1) / 0.9 / length;
    let values = second(XboxState { left_x: 3000, left_y: -3000, ..pad() });
    assert_near(values, [2.0 * forward * share, 2.0 * right * share, -7.0, 0.0], 1e-12);
}

#[test]
fn a_diagonal_stick_is_no_faster_than_a_straight_one() {
    // A stick in the corner of its square reads 1 both ways, √2 long. It is taken as 1 long, as on
    // the rig, so the speed is the most, 2 m/s, at 45° from forward.
    let yaw = 0.7;
    for (left_x, left_y) in [(FULL, LEAST), (FULL, FULL), (LEAST, LEAST), (LEAST, FULL)] {
        let values = asked(settings(), XboxState { left_x, left_y, ..pad() }, &facing(yaw, -7.0, 2.0));
        let speed = values[0].hypot(values[1]);
        assert!((speed - 2.0).abs() < 1e-12, "({left_x}, {left_y}): {speed} m/s");
        let (forward, right) = (-f64::from(left_y.signum()), f64::from(left_x.signum()));
        let direction = yaw + right.atan2(forward);
        assert!((values[1].atan2(values[0]) - direction).abs() < 1e-12, "({left_x}, {left_y}): {values:?}");
    }
}

#[test]
fn with_the_defaults_each_stick_all_the_way_asks_for_the_most_of_its_limit() {
    // flightstack's 3 m/s over the ground and 1 rad/s of yaw rate.
    let here = facing(0.0, -7.0, 2.0);
    let defaults = PilotSettings::default;
    assert_near(asked(defaults(), XboxState { left_y: LEAST, ..pad() }, &here), [3.0, 0.0, -7.0, 0.0], 1e-12);
    assert_near(asked(defaults(), XboxState { right_x: FULL, ..pad() }, &here), [0.0, 0.0, -7.0, 1.0], 1e-12);
}

#[test]
fn sticks_at_rest_ask_for_no_motion_and_the_height_it_is_at() {
    assert_eq!(asked(settings(), pad(), &facing(1.0, -7.0, 2.0)), [0.0, 0.0, -7.0, 0.0]);
}

#[test]
fn until_a_connected_controller_is_heard_it_says_nothing_and_after_it_never_stops() {
    // Wired on the ground, or to a vehicle that something else flies, it leaves it be: nothing
    // heard, or a controller that says it is not connected, and it sends nothing.
    let mut pilot = Pilot::new(settings()).unwrap();
    let at = |n: u32| facing(1.0, -7.0, 2.0 + f64::from(n) / 16.0);
    assert_eq!(pilot.answer(&at(0)), Ok(None));
    pilot.hear(XboxState { left_y: LEAST, ..XboxState::default() });
    assert_eq!(pilot.answer(&at(1)), Ok(None));
    // From the first connected controller on, it answers every estimate: a pilot lost, not
    // connected or not heard for its timeout, is let go of, and it holds the vehicle where it is.
    pilot.hear(pad());
    assert_eq!(pilot.answer(&at(2)).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.0]);
    pilot.hear(XboxState::default());
    assert_eq!(pilot.answer(&at(3)).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.0]);
    for n in 4..40 {
        assert_eq!(pilot.answer(&at(n)).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.0], "at {n}/16 s");
    }
}

#[test]
fn a_controller_that_says_it_is_not_connected_is_let_go_of() {
    // One that says it is not connected, whatever else it says, is let go of, as if its sticks
    // were: what it held is held, and the height is where the vehicle is now.
    let mut pilot = Pilot::new(settings()).unwrap();
    let pushed = XboxState { left_y: LEAST, right_x: FULL, right_trigger: FULL, ..pad() };
    pilot.hear(pushed);
    pilot.answer(&facing(1.0, -7.0, 2.0)).unwrap();
    pilot.answer(&facing(1.0, -7.05, 2.0625)).unwrap();
    pilot.hear(XboxState { connected: false, ..pushed });
    assert_eq!(pilot.answer(&facing(1.0, -7.1, 2.125)).unwrap().unwrap().values, [0.0, 0.0, -7.1, 0.0]);
}

#[test]
fn a_controller_not_heard_for_the_timeout_is_no_pilot_until_it_is_heard_again() {
    // Heard once, before the estimate of 1 s: it is believed up to 0.25 s of the estimates' time
    // from that estimate, and then let go of, until it is heard again.
    let at = |n: u32| facing(0.0, -7.0, 1.0 + f64::from(n) / 16.0);
    let forward = XboxState { left_y: LEAST, ..pad() };
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(forward);
    for n in 0..=4 {
        assert_eq!(pilot.answer(&at(n)).unwrap().unwrap().values, [2.0, 0.0, -7.0, 0.0], "at {n}/16 s");
    }
    for n in 5..=8 {
        assert_eq!(pilot.answer(&at(n)).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.0], "at {n}/16 s");
    }
    pilot.hear(forward);
    assert_eq!(pilot.answer(&at(9)).unwrap().unwrap().values, [2.0, 0.0, -7.0, 0.0]);
}

#[test]
fn an_estimate_of_the_same_moment_as_the_last_is_passed_over() {
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { right_trigger: FULL, ..pad() });
    pilot.answer(&facing(0.0, -7.0, 1.0)).unwrap();
    let before = pilot.clone();
    assert_eq!(pilot.answer(&facing(0.0, -8.0, 1.0)), Ok(None));
    assert_eq!(pilot, before);
}

#[test]
fn time_that_goes_back_or_a_gap_starts_the_height_again_where_the_vehicle_is() {
    // Raised for a sixteenth, then an estimate 0.125 s on, past the 0.1 s it steps across: the
    // height held starts again where the vehicle is, and moves on from the next. Then the world
    // starts again at 0.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { right_trigger: FULL, ..pad() });
    let down =
        |pilot: &mut Pilot, down: f64, time: f64| pilot.answer(&facing(0.0, down, time)).unwrap().unwrap().values[2];
    assert_eq!(down(&mut pilot, -7.0, 1.0), -7.0);
    assert_eq!(down(&mut pilot, -7.0, 1.0625), -7.09375);
    assert_eq!(down(&mut pilot, -7.5, 1.1875), -7.5);
    assert_eq!(down(&mut pilot, -7.5, 1.25), -7.59375);
    pilot.hear(XboxState { right_trigger: FULL, ..pad() });
    assert_eq!(down(&mut pilot, -2.0, 0.0), -2.0);
    assert_eq!(down(&mut pilot, -2.0, 0.0625), -2.09375);
}

#[test]
fn a_controller_heard_before_the_world_started_again_is_not_believed_after() {
    // Heard at 5 s and believed then; the world starts again at 0, and its clock runs on toward
    // 5 s. Were the controller's age counted again, it would be believed for a quarter second of
    // the new world; it was let go of, and only a new state is.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { left_y: LEAST, ..pad() });
    assert_eq!(pilot.answer(&facing(0.0, -7.0, 5.0)).unwrap().unwrap().values[0], 2.0);
    // On past 5 s of the new world, where its age would be none again.
    for n in 0..=84 {
        let values = pilot.answer(&facing(0.0, -7.0, f64::from(n) / 16.0)).unwrap().unwrap().values;
        assert_eq!(values, [0.0, 0.0, -7.0, 0.0], "at {n}/16 s of the new world");
    }
}

#[test]
fn a_controller_heard_after_an_estimates_time_is_not_believed_at_it() {
    // Believed at 5 s; the world starts again a tenth of a second earlier, at 4.9 s. The
    // controller is a tenth of a second younger than nothing there: not believed, any more than
    // one a tenth of a second old would be were the timeout less.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { left_y: LEAST, ..pad() });
    assert_eq!(pilot.answer(&facing(0.0, -7.0, 5.0)).unwrap().unwrap().values[0], 2.0);
    assert_eq!(pilot.answer(&facing(0.0, -7.0, 4.9)).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.0]);
}

#[test]
fn a_refused_estimate_does_not_start_a_controllers_age() {
    // Heard, then an estimate at 1 s that is refused, then one at 1.5 s: the controller's age is
    // counted from the first estimate taken, 1.5 s, not from the one refused, which would make it
    // half a second old, past its quarter-second timeout.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { left_y: LEAST, ..pad() });
    let refused = Motion { position: [f64::NAN, 0.0, -7.0], ..facing(0.0, -7.0, 1.0) };
    assert!(pilot.answer(&refused).is_err());
    assert_eq!(pilot.answer(&facing(0.0, -7.0, 1.5)).unwrap().unwrap().values, [2.0, 0.0, -7.0, 0.0]);
}

#[test]
fn an_estimate_with_a_number_that_is_not_one_is_refused_and_changes_nothing() {
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { right_trigger: FULL, left_y: LEAST, ..pad() });
    pilot.answer(&facing(0.0, -7.0, 1.0)).unwrap();
    let before = pilot.clone();
    let good = facing(0.0, -7.0, 1.0625);
    for (broken, name) in [
        (Motion { time: f64::NAN, ..good }, "time"),
        (Motion { time: f64::INFINITY, ..good }, "time"),
        (Motion { position: [0.0, 0.0, f64::NAN], ..good }, "motion"),
        (Motion { velocity: [f64::INFINITY, 0.0, 0.0], ..good }, "motion"),
        (Motion { attitude: [0.0; 4], ..good }, "attitude"),
        (Motion { attitude: [f64::NAN, 0.0, 0.0, 1.0], ..good }, "attitude"),
    ] {
        let reason = pilot.answer(&broken).expect_err(&format!("{broken:?} should be refused"));
        assert!(reason.contains(name), "{reason}");
        assert_eq!(pilot, before);
    }
    // And the next good one is answered as if those had never come.
    assert_eq!(pilot.answer(&good), before.clone().answer(&good));
}

#[test]
fn its_heading_is_its_fronts_level_direction_and_pitched_straight_up_or_down_its_rights() {
    // Facing 1 rad, rolled 0.3 and pitched 0.4: the heading is the level direction of its front,
    // the yaw of yaw, then pitch, then roll, as the cascade takes it.
    let forward = XboxState { left_y: LEAST, ..pad() };
    let along = |attitude: DQuat| {
        let values = asked(settings(), forward, &Motion { attitude: attitude.to_array(), ..facing(0.0, -7.0, 2.0) });
        values[1].atan2(values[0])
    };
    let tilted = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_y(0.4) * DQuat::from_rotation_x(0.3);
    assert!((along(tilted) - 1.0).abs() < 1e-12, "{}", along(tilted));
    // Facing 1 rad and pitched a quarter turn up or down, its front points up or down and has no
    // level part. Its right is still level, and a quarter turn to the left of that is the way it
    // faced: forward on the stick is that way.
    for pitch in [FRAC_PI_2, -FRAC_PI_2] {
        let straight = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_y(pitch);
        assert!((along(straight) - 1.0).abs() < 1e-12, "pitched {pitch}: {}", along(straight));
    }
    // There a roll is a turn about the vertical front, and turns the right with it: pitched up,
    // rolled 0.3 to the right turns the right 0.3 to the left, and the heading with it.
    let rolled = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_y(FRAC_PI_2) * DQuat::from_rotation_x(0.3);
    assert!((along(rolled) - 0.7).abs() < 1e-12, "{}", along(rolled));
}

#[test]
fn the_defaults_are_the_rigs_dead_zone_and_flightstacks_limits() {
    let defaults = PilotSettings::default();
    assert_eq!((defaults.deadzone, defaults.max_speed, defaults.max_yaw_rate), (0.12, 3.0, 1.0));
    assert_eq!((defaults.max_climb, defaults.max_descent, defaults.timeout), (2.0, 1.0, 0.25));
    assert_eq!(defaults.check(), Ok(()));
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let settings: PilotSettings = serde_json::from_value(json!({ "max_speed": 1.5, "timeout": 0.5 })).unwrap();
    assert_eq!(settings, PilotSettings { max_speed: 1.5, timeout: 0.5, ..PilotSettings::default() });
    assert!(serde_json::from_value::<PilotSettings>(json!({ "max_sped": 1.5 })).is_err());
}

#[test]
fn settings_that_make_no_commander_are_refused_by_name() {
    let fine = PilotSettings::default;
    for (settings, name) in [
        (PilotSettings { deadzone: 1.0, ..fine() }, "deadzone"),
        (PilotSettings { deadzone: -0.1, ..fine() }, "deadzone"),
        (PilotSettings { deadzone: f64::NAN, ..fine() }, "deadzone"),
        (PilotSettings { max_speed: -1.0, ..fine() }, "max_speed"),
        (PilotSettings { max_speed: f64::INFINITY, ..fine() }, "max_speed"),
        (PilotSettings { max_climb: f64::NAN, ..fine() }, "max_climb"),
        (PilotSettings { max_descent: -0.5, ..fine() }, "max_descent"),
        (PilotSettings { max_yaw_rate: f64::NAN, ..fine() }, "max_yaw_rate"),
        (PilotSettings { timeout: 0.0, ..fine() }, "timeout"),
        (PilotSettings { timeout: f64::INFINITY, ..fine() }, "timeout"),
    ] {
        let reason = settings.check().expect_err(&format!("{settings:?} should be refused"));
        assert!(reason.contains(name), "{reason}");
        assert_eq!(Pilot::new(settings).err(), Some(reason));
    }
    // A limit of 0 keeps that still: the stick for it does nothing.
    let still = PilotSettings { max_speed: 0.0, ..settings() };
    assert_eq!(asked(still, XboxState { left_y: LEAST, ..pad() }, &facing(0.0, -7.0, 2.0)), [0.0, 0.0, -7.0, 0.0]);
}

/// Level and facing north, at `position` north and east 7 m up, going `velocity` north and east,
/// at `time`.
fn going(position: [f64; 2], velocity: [f64; 2], time: f64) -> Motion {
    Motion {
        time,
        position: [position[0], position[1], -7.0],
        velocity: [velocity[0], velocity[1], 0.0],
        ..Motion::ORIGIN
    }
}

fn level(values: [f64; 4]) -> DVec2 {
    DVec2::new(values[0], values[1])
}

/// What `pilot` would ask, north and east, for `motion`, leaving it as it is.
fn would_ask(pilot: &Pilot, motion: Motion) -> DVec2 {
    level(pilot.clone().answer(&motion).unwrap().unwrap().values)
}

fn assert_close(actual: DVec2, expected: [f64; 2]) {
    assert!((actual - DVec2::from_array(expected)).length() < 1e-12, "{actual}, not {expected:?}");
}

#[test]
fn let_go_of_the_left_stick_it_asks_for_a_velocity_toward_a_place_ahead_of_it() {
    // Flown forward, at (3, −4) going (1.5, 0.75) m/s when let go: the place is 4/3 s of that on,
    // at (5, −3), and what it asks is 3·((5, −3) − ((3, −4) + (1.5, 0.75))) = (1.5, 0.75), the
    // velocity it has: nothing jumps.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(XboxState { left_y: LEAST, ..pad() });
    pilot.answer(&going([3.0, -4.0], [1.5, 0.75], 1.0)).unwrap();
    pilot.hear(pad());
    let let_go = pilot.answer(&going([3.0, -4.0], [1.5, 0.75], 1.0625)).unwrap().unwrap().values;
    assert_close(level(let_go), [1.5, 0.75]);
    // Then, wherever the vehicle is: at (4, −3) going (0.5, 0), toward the place from 4.5 m on,
    // 3·(0.5, 0); at rest on the place, nothing; going past it, back.
    assert_close(would_ask(&pilot, going([4.0, -3.0], [0.5, 0.0], 1.125)), [1.5, 0.0]);
    assert_close(would_ask(&pilot, going([5.0, -3.0], [0.0, 0.0], 1.125)), [0.0, 0.0]);
    assert_close(would_ask(&pilot, going([5.2, -3.0], [0.1, 0.0], 1.125)), [-0.9, 0.0]);
    // The turn and the triggers go on working meanwhile, and the place stays.
    pilot.hear(XboxState { right_x: FULL, right_trigger: FULL, ..pad() });
    let values = pilot.answer(&going([5.0, -3.0], [0.0, 0.0], 1.125)).unwrap().unwrap().values;
    assert_close(level(values), [0.0, 0.0]);
    assert_eq!((values[2], values[3]), (-7.0 - 1.5 / 16.0, 0.8));
    let values = pilot.answer(&going([5.0, -3.0], [0.0, 0.0], 1.1875)).unwrap().unwrap().values;
    assert_close(level(values), [0.0, 0.0]);
    assert_eq!(values[2], -7.0 - 3.0 / 16.0);
    // Moved again, the stick is flown; let go again, a new place is taken from there: going
    // 1.5 m/s east from (8, 0), (8, 2).
    pilot.hear(XboxState { left_x: FULL, ..pad() });
    assert_close(level(pilot.answer(&going([5.0, -3.0], [0.0, 0.0], 1.25)).unwrap().unwrap().values), [0.0, 2.0]);
    pilot.hear(pad());
    pilot.answer(&going([8.0, 0.0], [0.0, 1.5], 1.3125)).unwrap();
    assert_close(would_ask(&pilot, going([8.0, 2.0], [0.0, 0.0], 1.375)), [0.0, 0.0]);
}

#[test]
fn the_way_back_to_the_place_is_no_faster_than_the_sticks_most() {
    // Stopped at (3, −4), and then an estimate 10 m off it, as one that jumps when a fix comes
    // back after fixes were lost. The law asks for 3 m/s a metre, 30 m/s; it asks for the most the
    // stick may, 2 m/s, the way the law points, toward the place: (−2, 0) from 10 m north of it,
    // (−1.2, −1.6) from 6 m north and 8 m east. A tenth of a metre off, what the law gives,
    // 0.3 m/s.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(pad());
    pilot.answer(&going([3.0, -4.0], [0.0, 0.0], 1.0)).unwrap();
    assert_close(would_ask(&pilot, going([13.0, -4.0], [0.0, 0.0], 1.0625)), [-2.0, 0.0]);
    assert_close(would_ask(&pilot, going([9.0, 4.0], [0.0, 0.0], 1.0625)), [-1.2, -1.6]);
    assert_close(would_ask(&pilot, going([3.1, -4.0], [0.0, 0.0], 1.0625)), [-0.3, 0.0]);
    // Moving, the law's own direction, shortened: at (13, −4) going 1 m/s south, 3·((3, −4) −
    // (12, −4)) = (−27, 0) of it, which is 2 m/s south.
    assert_close(would_ask(&pilot, going([13.0, -4.0], [-1.0, 0.0], 1.0625)), [-2.0, 0.0]);
    // With a most of 0 the vehicle is kept still over the ground: it is not brought back either.
    let mut still = Pilot::new(PilotSettings { max_speed: 0.0, ..settings() }).unwrap();
    still.hear(pad());
    still.answer(&going([3.0, -4.0], [0.0, 0.0], 1.0)).unwrap();
    assert_close(would_ask(&still, going([13.0, -4.0], [0.0, 0.0], 1.0625)), [0.0, 0.0]);
}

#[test]
fn a_controller_lost_in_flight_stops_the_vehicle_as_if_let_go() {
    // Not connected, or not heard for its quarter-second timeout: the place is taken as for a
    // stick let go, from where the vehicle is and how fast it goes then.
    for lost in [Some(XboxState::default()), None] {
        let mut pilot = Pilot::new(settings()).unwrap();
        pilot.hear(XboxState { left_y: LEAST, ..pad() });
        pilot.answer(&going([0.0, 0.0], [1.5, 0.0], 1.0)).unwrap();
        if let Some(state) = lost {
            pilot.hear(state);
        }
        // Lost by its age at 1.3125 s, by its word at once.
        for n in 1..=5 {
            pilot.answer(&going([0.09375 * f64::from(n), 0.0], [1.5, 0.0], 1.0 + f64::from(n) / 16.0)).unwrap();
        }
        let values = pilot.answer(&going([1.5, 0.0], [0.5, 0.0], 1.375)).unwrap().unwrap().values;
        // Taken at once, at 0.09375 m going 1.5 m/s: the place is 2 m on from there. Taken by its
        // age at 1.3125 s, at 0.46875 m. From 1.5 m going 0.5 m/s, 3·(place − 2).
        let place = if lost.is_some() { 0.09375 } else { 0.46875 } + 1.5 * 4.0 / 3.0;
        assert!((values[0] - 3.0 * (place - 2.0)).abs() < 1e-12, "lost as {lost:?}: {values:?}");
    }
}

#[test]
fn heard_by_nothing_it_holds_nothing_and_takes_its_height_and_place_afresh() {
    // Holding 7 m up at (3, −4), as nothing hears: the vehicle is lifted to 10 m and carried to
    // (5, 0) by something else. What it asks when it is heard again is to stay there.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(pad());
    assert_eq!(pilot.answer(&going([3.0, -4.0], [0.0, 0.0], 1.0)).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.0]);
    pilot.unheard();
    let lifted = Motion { position: [5.0, 0.0, -10.0], ..going([5.0, 0.0], [0.0, 0.0], 1.0625) };
    assert_eq!(pilot.answer(&lifted).unwrap().unwrap().values, [0.0, 0.0, -10.0, 0.0]);
    // Heard, it keeps them: from (5, 0) at 10 m, drifted to (5.1, 0) at 10.2 m, back.
    let drifted = Motion { position: [5.1, 0.0, -10.2], ..going([5.1, 0.0], [0.0, 0.0], 1.125) };
    let values = pilot.answer(&drifted).unwrap().unwrap().values;
    assert!((values[0] + 0.3).abs() < 1e-12 && values[2] == -10.0, "{values:?}");
}

#[test]
fn new_settings_keep_what_it_holds_and_it_goes_on_answering() {
    // A controller lost, holding 7 m up: new settings do not make it silent, nor take a new height.
    let mut pilot = Pilot::new(settings()).unwrap();
    pilot.hear(pad());
    pilot.answer(&going([3.0, -4.0], [0.0, 0.0], 1.0)).unwrap();
    pilot.hear(XboxState::default());
    pilot.set_settings(PilotSettings { max_speed: 1.0, ..settings() }).unwrap();
    let moved = Motion { position: [3.0, -4.0, -7.5], ..going([3.0, -4.0], [0.0, 0.0], 1.0625) };
    assert_eq!(pilot.answer(&moved).unwrap().unwrap().values, [0.0, 0.0, -7.0, 0.0]);
    // And they are taken: the stick all the way is now 1 m/s.
    pilot.hear(XboxState { left_y: LEAST, ..pad() });
    assert_eq!(pilot.answer(&going([3.0, -4.0], [0.0, 0.0], 1.125)).unwrap().unwrap().values[0], 1.0);
    // Bad ones are refused, by name, and change nothing.
    let before = pilot.clone();
    let reason = pilot.set_settings(PilotSettings { deadzone: 2.0, ..settings() }).unwrap_err();
    assert!(reason.contains("deadzone"), "{reason}");
    assert_eq!(pilot, before);
}

// In flight: the commander and the cascade, each on its defaults, flying the reference vehicle
// at 400 Hz, `triq-models`' multirotor on its free rigid body, in its air.
//
// The bounds come from the cascade's loops worked out on a level vehicle, its tilt following
// what its velocity loop asks 0.18 s late (its attitude loop and the rotors). Across, the
// velocity loop asks 0.1 g per m/s, 0.01 per m and less 0.1 per m/s²; the rotors' drag is
// c = 0.05·9.81 = 0.49 m/s² per m/s near hover, and the body's 0.0144 m/s² per (m/s)². Without
// the body's, V/V* = g(0.1s + 0.01)/((1 + 0.1g)s² + (0.1g + c)s + 0.01g): poles at −0.074 and
// −0.67 rad/s, and so a speed asked is reached as 1 − 0.29e^(−t/13.5 s) − 0.71e^(−0.67t),
// never more. Down, a height asked gives 1 m/s per m, less 0.4 per m/s; then 0.4 g per m/s, 0.01
// per m and less 0.1 per m/s², held to the throttle's 0.31 g up and 0.38 g down.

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
    /// Hovering level at `position`, facing `yaw`, with its rotors turning at the speed that
    /// makes its weight.
    fn hovering(position: [f64; 3], yaw: f64) -> Self {
        let settings = Settings::default();
        let blueprint = multirotor::blueprint(&settings).unwrap();
        let mut state = State::new(&settings).unwrap();
        let speed = (blueprint.mass * GRAVITY / settings.rotors.len() as f64 / settings.thrust_constant).sqrt();
        state.speeds.iter_mut().for_each(|each| *each = speed);
        let body = triq_models::Motion {
            position: DVec3::from_array(position),
            velocity: DVec3::ZERO,
            attitude: DQuat::from_rotation_z(yaw),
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

/// One moment of a flight: its time, the body then, and what the commander asked.
struct Moment {
    time: f64,
    body: triq_models::Motion,
    command: ControlCommand,
}

/// Fly `vehicle` for `seconds` with the commander and the cascade on `pilot` settings and the
/// cascade's defaults, the controller doing what `hand` says at each moment.
fn fly(pilot: PilotSettings, vehicle: &mut Vehicle, hand: &dyn Fn(f64) -> XboxState, seconds: f64) -> Vec<Moment> {
    fly_heard(pilot, vehicle, &|time| Some(hand(time)), seconds)
}

/// The same, with a controller heard only when `hand` says something.
fn fly_heard(
    pilot: PilotSettings,
    vehicle: &mut Vehicle,
    hand: &dyn Fn(f64) -> Option<XboxState>,
    seconds: f64,
) -> Vec<Moment> {
    let mut pilot = Pilot::new(pilot).unwrap();
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    let steps = (seconds / DT).round() as usize;
    let mut flight = Vec::with_capacity(steps);
    for n in 0..steps {
        let time = n as f64 * DT;
        let motion = vehicle.motion(time);
        if let Some(state) = hand(time) {
            pilot.hear(state);
        }
        let command = pilot.answer(&motion).unwrap().expect("every estimate is answered");
        let wrench = cascade.step(&motion, &command, DT).unwrap();
        flight.push(Moment { time, body: vehicle.body, command });
        vehicle.step(&wrench);
    }
    flight
}

fn after(flight: &[Moment], seconds: f64) -> impl Iterator<Item = &Moment> {
    flight.iter().filter(move |moment| moment.time >= seconds)
}

fn at(flight: &[Moment], seconds: f64) -> &Moment {
    after(flight, seconds).next().expect("the flight lasts that long")
}

fn farthest(distances: impl Iterator<Item = f64>) -> f64 {
    distances.fold(0.0, f64::max)
}

fn forward(_: f64) -> XboxState {
    XboxState { left_y: LEAST, ..pad() }
}

#[test]
fn held_forward_it_reaches_the_speed_asked_and_holds_it() {
    // Facing 0.5 rad, 10 m up, the left stick all the way forward: 3 m/s that way. As worked out
    // above, it is 1.3% short after 45 s and closing, and never faster; the body's drag, a tenth
    // of the rotors' at 3 m/s, makes it a little slower. It holds the height and the heading.
    let mut vehicle = Vehicle::hovering([0.0, 0.0, -10.0], 0.5);
    let flight = fly(PilotSettings::default(), &mut vehicle, &forward, 60.0);
    let along = DVec3::new(0.5f64.cos(), 0.5f64.sin(), 0.0);
    let fastest = farthest(flight.iter().map(|moment| moment.body.velocity.dot(along)));
    assert!(fastest < 3.03, "it reached {fastest} m/s");
    for moment in &flight {
        let (time, body) = (moment.time, moment.body);
        assert!((body.position.z + 10.0).abs() < 0.05, "at {time} s: {}", body.position);
        // Over the ground, square to the way it faces: the height is the line above.
        let level = body.velocity.truncate().extend(0.0);
        let across = level - level.dot(along) * along;
        assert!(across.length() < 0.01, "at {time} s it slides at {across} m/s");
        assert!((vehicle_heading(&body) - 0.5).abs() < 0.01, "at {time} s it faces {}", vehicle_heading(&body));
        if time >= 45.0 {
            let speed = body.velocity.dot(along);
            assert!(speed > 0.975 * 3.0, "at {time} s it goes at {speed} m/s");
        }
    }
}

fn vehicle_heading(body: &triq_models::Motion) -> f64 {
    let front = body.attitude * DVec3::X;
    front.y.atan2(front.x)
}

/// How a vehicle stops, from `let_go` seconds into `flight` on, heading north: the most it goes
/// on, the most it comes back from the farthest it went, and when it is last as fast as 0.1 m/s.
fn stopping(flight: &[Moment], let_go: f64) -> (f64, f64, f64) {
    let start = at(flight, let_go).body.position.x;
    let (mut far, mut back, mut moving) = (0.0f64, 0.0f64, 0.0f64);
    for moment in after(flight, let_go) {
        let on = moment.body.position.x - start;
        far = far.max(on);
        back = back.max(far - on);
        if moment.body.velocity.truncate().length() >= 0.1 {
            moving = moment.time - let_go;
        }
    }
    (far, back, moving)
}

#[test]
fn let_go_it_stops_and_stays() {
    // Forward at 1, 2 and 3 m/s for 30 s and for 2 s, then let go. The cascade's velocity loops
    // have learned to hold the rotors' drag, c·v, in their integrals of the velocity error, at
    // 0.01 g per metre of it: after a long flight c·v/(g·0.01), 5 s times v. Asked for no speed,
    // a vehicle goes on until that is unlearned, as many metres again: 15 m from 3 m/s. Asked
    // for k·(place − (p + τv)), the integral of what it is asked less what it does is
    // −k∫(p − place) dt − (1 + kτ)·D, D the way it goes; for that to unlearn the 5 s·v with the
    // vehicle never past the place, D·(1 + kτ) is at least 5 s·v. With the place where that asks
    // for the velocity it has, D = (1/k + τ)·v; k = 3/s and τ = 1 s make (1 + kτ)²/k = 5.3 s, more
    // than the 5 s, and D = 4/3 s of the speed: 4 m from 3 m/s, closing within a few seconds.
    // Bounds: still, slower than 0.1 m/s, within 8 s; no more than 5 m on from 3 m/s, and as
    // much less from less; never back by more than half a metre; and on the place within 5 cm
    // after 30 s. Flown, from 3 m/s after 30 s: 4.1 m, 0.26 m back, still after 3.2 s; it creeps
    // back to the place at no more than 3 cm/s as the integrals unlearn what is left.
    for speed in [1.0, 2.0, 3.0] {
        for held in [30.0, 2.0] {
            let mut vehicle = Vehicle::hovering([0.0, 0.0, -10.0], 0.0);
            // With no dead zone, the stick is read as its share of the way, of 3 m/s.
            let stick = XboxState { left_y: (-speed / 3.0 * 32768.0) as i16, ..pad() };
            let hand = |time: f64| if time < held { stick } else { pad() };
            let settings = PilotSettings { deadzone: 0.0, ..PilotSettings::default() };
            let flight = fly(settings, &mut vehicle, &hand, held + 40.0);
            let (on, back, moving) = stopping(&flight, held);
            let name = format!("from {} m/s after {held} s", at(&flight, held).body.velocity.x);
            assert!(on <= 5.0 * speed / 3.0, "{name} it went on {on} m");
            assert!(back <= 0.5, "{name} it came back {back} m");
            assert!(moving <= 8.0, "{name} it moved until {moving} s after");
            // It settles on the place it took, 4/3 s of the velocity it had on.
            let let_go = at(&flight, held).body;
            let place = let_go.position + let_go.velocity * (4.0 / 3.0);
            for moment in after(&flight, held + 30.0) {
                let (time, body) = (moment.time, moment.body);
                let off = (body.position - place).truncate().length();
                assert!(off < 0.05, "{name}, at {time} s it is {off} m from the place");
            }
            for moment in &flight {
                let (time, body) = (moment.time, moment.body);
                assert!(
                    (body.position.z + 10.0).abs() < 0.05 && body.position.y.abs() < 0.01,
                    "at {time} s: {}",
                    body.position
                );
                assert!(vehicle_heading(&body).abs() < 0.01, "at {time} s it faces {}", vehicle_heading(&body));
            }
        }
    }
}

#[test]
fn a_controller_lost_in_flight_stops_the_vehicle_where_it_was_lost() {
    // Forward at 3 m/s for 30 s, and then the controller says it is unplugged, or falls silent
    // and is let go of a quarter of a second later: it stops as if let go there, within the same
    // bounds.
    for lost in [Some(XboxState::default()), None] {
        let mut vehicle = Vehicle::hovering([0.0, 0.0, -10.0], 0.0);
        let hand = |time: f64| if time < 30.0 { Some(forward(time)) } else { lost };
        let flight = fly_heard(PilotSettings::default(), &mut vehicle, &hand, 60.0);
        let let_go = if lost.is_some() { 30.0 } else { 30.25 };
        let (on, back, moving) = stopping(&flight, let_go);
        assert!(on <= 5.0 && back <= 0.5 && moving <= 8.0, "lost as {lost:?}: {on} m on, {back} m back, {moving} s");
        assert!(after(&flight, 30.0).all(|moment| (moment.body.position.z + 10.0).abs() < 0.05), "lost as {lost:?}");
    }
}

#[test]
fn moved_10_m_off_its_place_while_stopped_it_comes_back_no_faster_than_its_most() {
    // Hovering on its place, and at 5 s the estimate jumps 6 m north and 8 m west, 10 m: here the
    // vehicle is moved, so that the estimate and the truth agree. It is asked for its most,
    // 3 m/s, toward the place, until 3 m/s a metre from where it will be a second on is less:
    // from 4 m out at 3 m/s. The velocity loops reach a speed asked without passing it (above),
    // 2 m/s in 3 s and 6 m in 4 s, so it is back within 0.1 m after some 7 s, and no faster than
    // 3 m/s and their own 1%. Bounds: back within 0.1 m and still within 10 s; never faster than
    // 3.03 m/s; past the place by no more than half a metre. Flown: 2.25 m/s at most, within
    // 0.1 m after 6.9 s, past the place by 0.08 m, still after 7.6 s. With no limit it was asked
    // for 30 m/s, tilted to the cascade's 25°, went at 4.4 m/s and was back only after 9.1 s.
    let mut pilot = Pilot::new(PilotSettings::default()).unwrap();
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    let mut vehicle = Vehicle::hovering([0.0, 0.0, -10.0], 0.0);
    let (place, jump) = (DVec3::new(0.0, 0.0, -10.0), DVec3::new(6.0, -8.0, 0.0));
    let (mut fastest, mut back, mut moving, mut passed) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    for n in 0..(25.0 / DT) as usize {
        let time = n as f64 * DT;
        if n == (5.0 / DT) as usize {
            vehicle.body.position += jump;
        }
        pilot.hear(pad());
        let motion = vehicle.motion(time);
        let command = pilot.answer(&motion).unwrap().expect("every estimate is answered");
        let wrench = cascade.step(&motion, &command, DT).unwrap();
        let (off, speed) = ((vehicle.body.position - place).truncate(), vehicle.body.velocity.truncate().length());
        if time >= 5.0 {
            fastest = fastest.max(speed);
            passed = passed.max(-off.dot(jump.truncate().normalize()));
            if off.length() >= 0.1 {
                back = time - 5.0;
            }
            if speed >= 0.1 {
                moving = time - 5.0;
            }
        }
        assert!((vehicle.body.position.z + 10.0).abs() < 0.05, "at {time} s: {}", vehicle.body.position);
        vehicle.step(&wrench);
    }
    assert!(fastest <= 3.03, "it went at {fastest} m/s");
    assert!(back <= 10.0 && moving <= 10.0, "it was back within 0.1 m after {back} s, still after {moving} s");
    assert!(passed <= 0.5, "it passed the place by {passed} m");
}

#[test]
fn turning_while_flying_forward_it_flies_a_circle_of_its_speed_over_the_yaw_rate() {
    // All the way forward and all the way right, with the yaw rate held to 0.25 rad/s: the
    // velocity asked turns with the heading, 3 m/s along it, so the vehicle goes round to its
    // right, clockwise seen from above. The yaw rate is about the body's own down; tilted some 7°
    // into the turn and against the drag, its heading turns 1/cos 7° of it, 0.252 rad/s. Its
    // velocity loops answer a velocity turning at ω as V/V* above at iω: with the body's drag at
    // the speed it flies counted into c, 0.70 of it, 28° behind. So it flies at 2.11 m/s, and
    // round a circle of its speed over the heading's turn, 8.4 m, not the 12 m that 3 m/s would
    // make.
    let settings = PilotSettings { max_yaw_rate: 0.25, ..PilotSettings::default() };
    let hand = |_| XboxState { left_y: LEAST, right_x: FULL, ..pad() };
    let mut vehicle = Vehicle::hovering([0.0, 0.0, -10.0], 0.0);
    let flight = fly(settings, &mut vehicle, &hand, 120.0);
    // The last whole turn, by the heading: its centre is the mean of where it was.
    let turn: Vec<&Moment> = after(&flight, 120.0 - TAU / 0.252).collect();
    let centre = turn.iter().map(|moment| moment.body.position).sum::<DVec3>() / turn.len() as f64;
    let turned: f64 = turn
        .windows(2)
        .map(|pair| (vehicle_heading(&pair[1].body) - vehicle_heading(&pair[0].body) + PI).rem_euclid(TAU) - PI)
        .sum();
    let heading_rate = turned / (turn[turn.len() - 1].time - turn[0].time);
    assert!((heading_rate - 0.252).abs() < 0.002, "its heading turns at {heading_rate} rad/s");
    for moment in &turn {
        let (time, body) = (moment.time, moment.body);
        let velocity = body.velocity.truncate();
        let speed = velocity.length();
        assert!((speed - 2.11).abs() < 0.06, "at {time} s it goes at {speed} m/s");
        let radius = (body.position - centre).truncate().length();
        assert!((radius - speed / heading_rate).abs() < 0.02 * radius, "at {time} s it is {radius} m from the centre");
        // The centre is square to where it goes, to the right: the turn is to the right.
        let right = velocity.perp() / speed;
        let inward = (centre - body.position).truncate() / radius;
        assert!(inward.dot(right) > 0.99, "at {time} s the centre is not to its right");
        assert!((body.position.z + 10.0).abs() < 0.05, "at {time} s: {}", body.position);
        assert!((body.rates.z - 0.25).abs() < 0.01, "at {time} s it turns at {} rad/s", body.rates.z);
    }
}

#[test]
fn held_up_it_climbs_at_the_rate_asked_and_let_go_it_holds_the_height_it_was_let_go_at() {
    // The right trigger all the way for 6 s: the height held rises at 2 m/s, and the vehicle at
    // that once its loops have it, 2.8 m behind, within 0.8% from 5 s. Let go, the height held is
    // where the vehicle is then. It brakes at the most its throttle gives, 0.38 g, from 2 m/s, half a metre, and its
    // attitude's lag takes 0.3 m more; then it comes back, within 5 cm in 6 s. It neither moves
    // across nor turns.
    let mut vehicle = Vehicle::hovering([0.0, 0.0, -10.0], 0.0);
    let hand = |time: f64| if time < 6.0 { XboxState { right_trigger: FULL, ..pad() } } else { pad() };
    let flight = fly(PilotSettings::default(), &mut vehicle, &hand, 20.0);
    for moment in flight.iter().filter(|moment| (5.0..6.0).contains(&moment.time)) {
        let climb = -moment.body.velocity.z;
        assert!((climb - 2.0).abs() < 0.03, "at {} s it climbs at {climb} m/s", moment.time);
    }
    let let_go = at(&flight, 6.0);
    assert_eq!(let_go.command.values[2], let_go.body.position.z);
    let highest = after(&flight, 6.0).map(|moment| moment.body.position.z).fold(f64::MAX, f64::min);
    assert!(let_go.body.position.z - highest < 0.9, "it went on {} m up", let_go.body.position.z - highest);
    for moment in after(&flight, 12.0) {
        let off = moment.body.position.z - let_go.body.position.z;
        assert!(off.abs() < 0.05, "at {} s it is {off} m from where it was let go", moment.time);
        assert_eq!(moment.command.values[2], let_go.body.position.z);
    }
    for moment in &flight {
        let body = moment.body;
        assert!(body.position.truncate().length() < 0.01, "at {} s: {}", moment.time, body.position);
        assert!(vehicle_heading(&body).abs() < 0.01, "at {} s it faces {}", moment.time, vehicle_heading(&body));
    }
}
