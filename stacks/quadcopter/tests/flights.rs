//! A quadcopter on its own state, flown as plain structs in one loop: the reference multirotor
//! on the free rigid body over flat ground, and the planner, path manager, trajectory follower
//! and cascade, each with the settings `quadcopter_truth` gives it (`tests/support/plain.rs`).
//!
//! The bounds come from the legs' limits and what the tracks measured
//! (`triq-algorithm-controllers`' README, "How the tracks fly" and "The drag fed forward"). The
//! rotors' drag across their discs, the thrust times 0.05 s/m times the speed, is c = 0.05·g =
//! 0.49 m/s² per m/s near hover, and the follower is given the body's 0.05 s/m to feed it forward.
//! What is left is mostly the cascade's lag in tilting: its attitude loop, ω_n = 7.9 rad/s and
//! ζ = 0.63, and then the rotors' 0.02 s, which together lag what is asked by some 0.18 s. Taken
//! as a linear system, the follower's position loops (1.5 m/s² per m, 0.01 per m s, 1.0 per m/s
//! across) ask for an acceleration, c times the reference's velocity included, which the vehicle
//! makes through that lag, held back by c times its own velocity and by its body's drag,
//! 0.0144 m/s² per (m/s)². Integrated along a quintic leg at the default limits, 3 m/s and
//! 2.5 m/s², it is at most 0.303 m from its reference, along a leg of 4.5 to 5.1 m, the square's:
//! a shorter leg asks for less, and a longer one has less jerk at its ends (0.25 m at 2 m, 0.21 m
//! at 8 m, 0.075 m at 20 m and 0.074 m at 30 m). That is not behind it: lagging as it speeds up,
//! it falls 0.27 m behind, its loops ask for more to catch up, and it goes faster than its
//! reference, 3.13 m/s where that peaks at 2.79; then it brakes 0.18 s late, and is 0.30 m past
//! its reference, and its waypoint, as the leg ends. A step more of lag, of each node or of the
//! estimate, is 2.5 ms at 400 Hz and 10 ms at 100 Hz: 0.309 m and 0.327 m; two at 100 Hz, 0.352 m.
//! With nothing fed forward the same system falls 0.566 m behind the 5.10 m leg, 1.03 m behind
//! one of 20 m, and both are what is flown.
//!
//! Every flight is flown again with each of `FAULTS`, and each of those fails what it promises.
#[path = "support/plain.rs"]
mod plain;

use glam::DVec3;
use plain::{Delivery, FAULTS, Fault, Flight, Told, fly};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use triq_algorithm_path_managers::Action;
use triq_algorithm_path_planners::WaypointSettings;
use triq_message_types::Wrench;
use triq_message_types::phases::{
    FLYING, HOLDING, LANDED, LANDING, RETURNING, TAKEOFF_HOLDING, TAKING_OFF, name as phase_name,
};
use triq_models::multirotor::{self, allocation::Allocation, rotor};

const RATE: f64 = 400.0;

/// Within this of where it stays, by the end of each stay: the brief's 5 cm.
const HELD: f64 = 0.05;

/// The farthest from the reference over any flight here, at either rate and with a step more of
/// lag: the linear system's 0.303 m, 0.309 m and 0.327 m.
const OFF: f64 = 0.35;

/// The same at 100 Hz with each node and the estimate a step late: the linear system's 0.352 m.
const TWO_STEPS_OFF: f64 = 0.37;

/// The farthest from the reference along a leg of 30 m: the linear system's 0.074 m. Fed 0.8 of
/// the drag it is 0.26 m, and fed 1.2 of it 0.14 m.
const LONG_OFF: f64 = 0.1;

/// The most the body tilts: the cascade's 25° of roll and of pitch, to which the follower's
/// loops are held. Further, the cascade clips what it is asked, and the path is not flown as asked.
const TILT: f64 = 25.0;

/// The most torque the cascade gives about each of the body's axes, in newton metres.
const TORQUE: f64 = 10.0;

fn waypoint(position: [f64; 3], yaw: f64, hold_seconds: f64) -> WaypointSettings {
    WaypointSettings { position, yaw, hold_seconds, ..WaypointSettings::default() }
}

/// Four waypoints 5 m apart at 3 m up, facing north, at the default speed, each held 5 s: the
/// first 5 m north of where it takes off, and the last above it.
fn square() -> Vec<WaypointSettings> {
    let corners = [[5.0, 0.0], [5.0, 5.0], [0.0, 5.0], [0.0, 0.0]];
    corners.map(|[north, east]| waypoint([north, east, -3.0], 0.0, 5.0)).to_vec()
}

/// The phases a square flies through, each with the waypoint it is at.
const SQUARE: [(u32, i32); 10] = [
    (TAKING_OFF, -1),
    (TAKEOFF_HOLDING, -1),
    (FLYING, 0),
    (HOLDING, 0),
    (FLYING, 1),
    (HOLDING, 1),
    (FLYING, 2),
    (HOLDING, 2),
    (FLYING, 3),
    (HOLDING, 3),
];

/// What to tell, `after` seconds into the first stretch of `phase` at its waypoint, or of the
/// flight if there is no phase.
struct Cue {
    phase: Option<(u32, i32)>,
    after: f64,
    told: Option<Told>,
}

fn cue(phase: Option<(u32, i32)>, after: f64, told: Told) -> Cue {
    Cue { phase, after, told: Some(told) }
}

/// Each of `cues` told once, when it is due.
fn script(mut cues: Vec<Cue>) -> impl FnMut(&Flight, f64) -> Option<Told> {
    let mut began = vec![None; cues.len()];
    move |flight, time| {
        let now = flight.moments.last().and_then(|moment| moment.navigation).map(|n| (n.phase, n.waypoint));
        for (cue, began) in cues.iter_mut().zip(&mut began) {
            let since = match cue.phase {
                None => Some(0.0),
                Some(phase) => {
                    if now == Some(phase) {
                        began.get_or_insert(time);
                    }
                    *began
                }
            };
            if cue.told.is_some() && since.is_some_and(|since| time - since >= cue.after) {
                return cue.told.take();
            }
        }
        None
    }
}

/// The square, given at 1 s.
fn square_flight(rate_hz: f64, delivery: Delivery, fault: Option<Fault>) -> Flight {
    fly(rate_hz, delivery, fault, 45.0, script(vec![cue(None, 1.0, Told::Mission(square()))]))
}

/// Each phase it went through, with its waypoint, in order.
fn phases(flight: &Flight) -> Vec<(u32, i32)> {
    let mut seen: Vec<(u32, i32)> = Vec::new();
    for navigation in flight.moments.iter().filter_map(|moment| moment.navigation) {
        if seen.last() != Some(&(navigation.phase, navigation.waypoint)) {
            seen.push((navigation.phase, navigation.waypoint));
        }
    }
    seen
}

fn named(phases: &[(u32, i32)]) -> Vec<String> {
    phases.iter().map(|(phase, waypoint)| format!("{} {waypoint}", phase_name(*phase).unwrap_or("?"))).collect()
}

/// The farthest the body was from where the manager said it should be, while that was above the
/// ground: landing, it is sent on to half a metre below it, and stops on it.
fn farthest_off(flight: &Flight) -> f64 {
    let off = |moment: &plain::Moment| {
        let above = moment.trajectory.filter(|trajectory| trajectory.position[2] < 0.0);
        above.map(|trajectory| (moment.body.position - DVec3::from_array(trajectory.position)).length())
    };
    flight.moments.iter().filter_map(off).fold(0.0, f64::max)
}

/// A stretch of the flight in a phase that stays in one place, its brake into it included: its
/// phase and waypoint, when it began, where it stays, and how far the body was from there and
/// which way it faced when it ended.
#[derive(Debug)]
struct Stay {
    phase: (u32, i32),
    from: f64,
    place: DVec3,
    off: f64,
    heading: f64,
}

fn stays(flight: &Flight) -> Vec<Stay> {
    let mut stays: Vec<Stay> = Vec::new();
    let mut last = None;
    for moment in &flight.moments {
        let (Some(navigation), Some(trajectory)) = (moment.navigation, moment.trajectory) else {
            last = None;
            continue;
        };
        let phase = (navigation.phase, navigation.waypoint);
        if ![HOLDING, TAKEOFF_HOLDING].contains(&navigation.phase) {
            last = None;
            continue;
        }
        let place = DVec3::from_array(trajectory.position);
        let front = moment.body.attitude * DVec3::X;
        let (off, heading) = ((moment.body.position - place).length(), front.y.atan2(front.x));
        let staying = |from| Stay { phase, from, place, off, heading };
        match stays.last_mut().filter(|_| last == Some(phase)) {
            Some(stay) => *stay = staying(stay.from),
            None => stays.push(staying(moment.time)),
        }
        last = Some(phase);
    }
    stays
}

/// How far `heading` is from `yaw`, the short way round.
fn turned_off(heading: f64, yaw: f64) -> f64 {
    ((heading - yaw + PI).rem_euclid(TAU) - PI).abs()
}

/// What every flight promises: the phases it was told to go through, no farther than `bound`
/// from its reference, each stay reached within 5 cm by its end, nothing refused, and no limit
/// reached (`within_limits`).
fn kept(flight: &Flight, expected: &[(u32, i32)], bound: f64) -> Result<(), String> {
    within_limits(flight)?;
    let seen = phases(flight);
    if seen != expected {
        return Err(format!("its phases were {:?}, not {:?}", named(&seen), named(expected)));
    }
    let off = farthest_off(flight);
    if off > bound {
        return Err(format!("it was {off:.3} m from its reference, more than {bound} m"));
    }
    if let Some(stay) = stays(flight).into_iter().find(|stay| stay.off > HELD) {
        return Err(format!("it was {:.3} m from where it stays at the end of {stay:?}", stay.off));
    }
    match flight.refused.first() {
        Some(refused) => Err(format!("a node refused: {refused}")),
        None => Ok(()),
    }
}

/// Whether the body tilted less than `TILT`, and its rotors made every wrench the cascade sent as
/// it was asked (`made_as_asked`), with no torque at the cascade's limit.
fn within_limits(flight: &Flight) -> Result<(), String> {
    let model = triq_stack_quadcopter::Quadcopter::default().body.model;
    let allocation = Allocation::new(&model)?;
    for moment in &flight.moments {
        let tilt = (moment.body.attitude * DVec3::Z).z.clamp(-1.0, 1.0).acos().to_degrees();
        if tilt >= TILT {
            return Err(format!("it tilted {tilt:.2}° at {} s", moment.time));
        }
        let Some(wrench) = moment.wrench else { continue };
        if wrench.torque.iter().any(|torque| torque.abs() >= TORQUE) {
            return Err(format!("the cascade asked for {:?} N m at {} s", wrench.torque, moment.time));
        }
        made_as_asked(&model, &allocation, &wrench).map_err(|why| format!("at {} s, {why}", moment.time))?;
    }
    Ok(())
}

/// Whether the rotors of `model` make `wrench` as it is asked: `allocation` shares it out with
/// every rotor strictly between none of its thrust and all of it, and what they make, each at
/// the speed of its share, is the thrust and the torque asked. So nothing was clipped, and the
/// allocation did not raise the thrust to make a torque.
fn made_as_asked(model: &multirotor::Settings, allocation: &Allocation, wrench: &Wrench) -> Result<(), String> {
    let asked =
        triq_models::Wrench { force: DVec3::from_array(wrench.force), torque: DVec3::from_array(wrench.torque) };
    let thrusts = allocation.thrusts(&vec![0.0; model.rotors.len()], Some(&asked));
    let most = model.thrust_constant * model.top_speed.powi(2);
    if !thrusts.iter().all(|thrust| 0.0 < *thrust && *thrust < most) {
        return Err(format!("the rotors' shares of {wrench:?} are {thrusts:?} N, not all within 0 to {most:.1}"));
    }
    let mut made = triq_models::Wrench::default();
    for (rotor, thrust) in model.rotors.iter().zip(&thrusts) {
        let speed = (thrust / model.thrust_constant).sqrt();
        let pushed = rotor::wrench(rotor, speed, model.thrust_constant, model.torque_constant);
        (made.force, made.torque) = (made.force + pushed.force, made.torque + pushed.torque);
    }
    let close = |made: DVec3, asked: DVec3| (made - asked).length() <= 1e-9 * (1.0 + asked.length());
    if close(made.force, asked.force) && close(made.torque, asked.torque) {
        Ok(())
    } else {
        Err(format!("the rotors make {made:?} of {asked:?}"))
    }
}

/// Fly `flight` with no fault, which keeps what `check` asks, and with each fault, which does not.
fn flown_and_faulted(flight: impl Fn(Option<Fault>) -> Flight, check: impl Fn(&Flight) -> Result<(), String>) {
    let flown = flight(None);
    if let Err(broken) = check(&flown) {
        panic!("{broken}");
    }
    measured(&flown);
    for fault in FAULTS {
        assert!(check(&flight(Some(fault))).is_err(), "with {fault:?} it still flies as it should");
    }
}

/// What a flight measured, to read with `--nocapture`.
fn measured(flight: &Flight) {
    let stays = stays(flight);
    let held = stays.iter().map(|stay| stay.off).fold(0.0, f64::max);
    println!("farthest from its reference {:.3} m; at the end of its stays, {held:.4} m at most", farthest_off(flight));
    println!("touched down {:?}", flight.touchdowns);
}

#[test]
fn standing_with_no_mission_nothing_is_sent_and_its_rotors_are_still() {
    let flight = fly(RATE, Delivery::ON_TIME, None, 10.0, |_, _| None);
    let start = flight.moments[0].body;
    assert_eq!(start.position, DVec3::new(0.0, 0.0, -0.1), "its centre rests half its height up");
    for moment in &flight.moments {
        let sent = (moment.trajectory, moment.navigation, moment.command, moment.wrench);
        assert_eq!(sent, (None, None, None, None), "at {} s", moment.time);
        assert!(moment.rotors.iter().all(|speed| *speed == 0.0), "at {} s: {:?}", moment.time, moment.rotors);
        assert_eq!(moment.body, start, "at {} s", moment.time);
    }
    assert!(flight.refused.is_empty(), "{:?}", flight.refused);
}

#[test]
fn given_a_square_it_takes_off_flies_it_and_holds_at_each_corner() {
    // From the ground it climbs 1.9 m to 2 m up at 0.5 m/s in 7.125 s, holds 1 s, and flies
    // the corners, each leg 3.40 s but the first, 3.43 s: the last hold begins at 37.75 s.
    flown_and_faulted(|fault| square_flight(RATE, Delivery::ON_TIME, fault), |flight| kept(flight, &SQUARE, OFF));
    let flight = square_flight(RATE, Delivery::ON_TIME, None);
    let stays = stays(&flight);
    let last = stays.last().expect("it stays at the last corner");
    assert!((last.from - 37.75).abs() < 0.01, "{last:?}");
    for (stay, [north, east]) in stays[1..].iter().zip([[5.0, 0.0], [5.0, 5.0], [0.0, 5.0], [0.0, 0.0]]) {
        assert!((stay.place - DVec3::new(north, east, -3.0)).length() < 1e-9, "{stay:?}");
    }
}

#[test]
fn told_to_land_it_comes_down_and_lands_and_the_stack_goes_quiet_and_its_rotors_stop() {
    // Told to land 5 s into its hold at the last corner, it comes down from 3 m up to 0.5 m below
    // the ground at 0.4 m/s: a quintic leg of 3.5 m in 16.41 s. Its centre rests 0.1 m up, which
    // the leg passes where s = 2.9/3.5 = 0.8286, at u = 0.6938 of its time, going
    // 30u²(1 - u)²·3.5/16.41 = 0.2889 m/s. It reaches the ground, where s = 3/3.5, 0.361 s later,
    // and the body has been still since it touched down: a second after that it has landed.
    //
    // With the estimate a step late, as from an estimator, it may touch again, at a fraction of a
    // millimetre a second: what is promised is the first touch, and that it is at rest after.
    let estimated = Delivery { estimate_a_step_late: true, ..Delivery::ON_TIME };
    let landing = |delivery: Delivery, fault| {
        let told = script(vec![
            cue(None, 1.0, Told::Mission(square())),
            cue(Some((HOLDING, 3)), 5.0, Told::Action(Action::Land)),
        ]);
        fly(RATE, delivery, fault, 70.0, told)
    };
    let dt = 1.0 / RATE;
    let check = |flight: &Flight| -> Result<(), String> {
        let expected: Vec<(u32, i32)> = SQUARE.iter().copied().chain([(LANDING, -1), (LANDED, -1)]).collect();
        kept(flight, &expected, OFF)?;
        let Some(&(touched, speed)) = flight.touchdowns.first() else {
            return Err("it never touched down".into());
        };
        if (speed - 0.2889).abs() > 0.01 {
            return Err(format!("it touched down at {speed:.4} m/s, not at the 0.2889 its reference goes there"));
        }
        let landed = flight.moments.iter().find(|moment| moment.navigation.is_some_and(|n| n.phase == LANDED));
        let landed = landed.map_or(f64::INFINITY, |moment| moment.time);
        if (landed - touched - 1.361).abs() > 0.05 {
            return Err(format!("it landed at {landed} s, not 1.361 s after it touched down at {touched} s"));
        }
        // The follower follows its last trajectory for its 0.5 s, and the cascade its last command for
        // its 0.5 s more; the body acts on the last wrench for its 0.25 s and then lets its rotors go.
        // A step late, each is a step later.
        let last = |sent: fn(&plain::Moment) -> bool| flight.moments.iter().rev().find(|m| sent(m)).map(|m| m.time);
        let quiet = [
            ("trajectory", last(|m| m.trajectory.is_some()), landed),
            ("command", last(|m| m.command.is_some()), landed + 0.5),
            ("wrench", last(|m| m.wrench.is_some()), landed + 1.0),
        ];
        for (what, sent, when) in quiet {
            if !sent.is_some_and(|sent| (sent - when).abs() <= 2.5 * dt) {
                return Err(format!("its last {what} was at {sent:?} s, not at {when} s"));
            }
        }
        let mut stopped = flight.moments.iter().filter(|moment| moment.time >= landed + 1.5);
        if let Some(moment) = stopped.find(|moment| moment.rotors.iter().any(|speed| *speed > 0.01)) {
            return Err(format!("its rotors still turn at {:?} rad/s at {} s", moment.rotors, moment.time));
        }
        let end = flight.moments.last().expect("it flew").body;
        let beneath = (end.position - DVec3::new(0.0, 0.0, -0.1)).length();
        if end.velocity != DVec3::ZERO || beneath > HELD {
            return Err(format!(
                "it ended at {:?} going {:?}, not on the ground beneath its hold",
                end.position, end.velocity
            ));
        }
        Ok(())
    };
    flown_and_faulted(|fault| landing(Delivery::ON_TIME, fault), check);
    flown_and_faulted(|fault| landing(estimated, fault), check);
}

#[test]
fn told_to_return_in_mid_leg_it_turns_for_home_then_holds_where_it_is_told_and_goes_on() {
    // 1.5 s into the leg to the second corner it is told to return. Its brake takes it on east
    // for 1.6 s, and it turns for home; 3.5 s into its return, on the way home at speed, it is
    // told to hold, and 8 s into that hold to go on: it flies the rest of the square from the
    // second corner.
    let actions = |fault| {
        let told = script(vec![
            cue(None, 1.0, Told::Mission(square())),
            cue(Some((FLYING, 1)), 1.5, Told::Action(Action::Return)),
            cue(Some((RETURNING, -1)), 3.5, Told::Action(Action::Hold)),
            cue(Some((HOLDING, -1)), 8.0, Told::Action(Action::GoOn)),
        ]);
        fly(RATE, Delivery::ON_TIME, fault, 70.0, told)
    };
    let expected = [&SQUARE[..5], &[(RETURNING, -1), (HOLDING, -1), (FLYING, 1), (HOLDING, 1)], &SQUARE[6..]].concat();
    let check = |flight: &Flight| -> Result<(), String> {
        kept(flight, &expected, OFF)?;
        // Where it was told to return, where it was told to hold, and where it held: each nearer
        // home, above where it started, than the one before.
        let told = |phase: (u32, i32)| {
            let moment = flight.moments.iter().find(|m| m.navigation.is_some_and(|n| (n.phase, n.waypoint) == phase));
            moment.and_then(|moment| moment.trajectory).map(|trajectory| DVec3::from_array(trajectory.position))
        };
        let held = stays(flight).into_iter().find(|stay| stay.phase == (HOLDING, -1)).map(|stay| stay.place);
        let places = [told((RETURNING, -1)), told((HOLDING, -1)), held];
        let homeward = |place: Option<DVec3>| place.map_or(f64::NAN, |place| place.truncate().length());
        let [returned, holding, stayed] = places.map(homeward);
        if returned > holding && holding > stayed {
            Ok(())
        } else {
            Err(format!(
                "told to return at {:?}, told to hold at {:?}, it held at {:?}",
                places[0], places[1], places[2]
            ))
        }
    };
    flown_and_faulted(actions, check);
}

#[test]
fn a_second_mission_given_in_flight_is_flown_in_place_of_the_first() {
    // 0.5 s into the leg to the second corner, a mission of two waypoints: facing south 4 m up,
    // and facing west 2.5 m up. The planner sends it at the next second, 1.44 s into the leg at
    // 2.6 m/s, and the manager brakes from there and flies it. Each of its legs turns a half turn
    // or a quarter turn at 0.3 rad/s, and takes the time of its turn.
    let new = vec![waypoint([-3.0, 2.0, -4.0], PI, 5.0), waypoint([2.0, -3.0, -2.5], -FRAC_PI_2, 5.0)];
    let second = |fault| {
        let told = script(vec![
            cue(None, 1.0, Told::Mission(square())),
            cue(Some((FLYING, 1)), 0.5, Told::Mission(new.clone())),
        ]);
        fly(RATE, Delivery::ON_TIME, fault, 80.0, told)
    };
    let expected = [&SQUARE[..5], &[(FLYING, 0), (HOLDING, 0), (FLYING, 1), (HOLDING, 1)]].concat();
    let check = |flight: &Flight| -> Result<(), String> {
        kept(flight, &expected, OFF)?;
        // After the takeoff's and the first corner's, it stays at each new waypoint, facing its way.
        for (stay, waypoint) in stays(flight)[2..].iter().zip(&new) {
            let place = DVec3::from_array(waypoint.position);
            if (stay.place - place).length() > 1e-9 || turned_off(stay.heading, waypoint.yaw) > 0.02 {
                return Err(format!("it stayed at {stay:?}, not at {place} facing {}", waypoint.yaw));
            }
        }
        Ok(())
    };
    flown_and_faulted(second, check);
}

#[test]
fn after_a_long_leg_at_the_default_speed_it_holds_within_5_cm_of_its_waypoint() {
    // 30 m north from where it takes off: a quintic leg of 18.8 s at up to 3 m/s. Fed no drag, the
    // follower falls behind by up to c·3/kp = 0.98 m, and its integral, 0.01 per m s, learns what
    // it falls behind: at rest it stands past the waypoint by what it learned over kp, 6.2 cm 6 s
    // into its hold when tried, and lets it go only at ki/kp, 1/150 s. Fed the drag forward, it
    // never falls far enough behind to learn it; fed too little or too much, it is off the whole
    // way, by what is not fed over kp.
    let long = |fault| {
        let told = script(vec![cue(None, 1.0, Told::Mission(vec![waypoint([30.0, 0.0, -3.0], 0.0, 6.0)]))]);
        fly(RATE, Delivery::ON_TIME, fault, 36.0, told)
    };
    flown_and_faulted(long, |flight| kept(flight, &SQUARE[..4], LONG_OFF));
}

#[test]
fn the_square_flown_at_100_hz_with_each_node_or_the_estimate_a_step_late_keeps_its_bounds() {
    let late = |nodes_a_step_late, estimate_a_step_late| Delivery { nodes_a_step_late, estimate_a_step_late };
    let flights = [
        (100.0, Delivery::ON_TIME, OFF),
        (RATE, Delivery::OVER_TRIQ, OFF),
        (100.0, Delivery::OVER_TRIQ, OFF),
        (RATE, late(false, true), OFF),
        (100.0, late(false, true), OFF),
        (RATE, late(true, true), OFF),
        (100.0, late(true, true), TWO_STEPS_OFF),
    ];
    for (rate_hz, delivery, bound) in flights {
        let flight = square_flight(rate_hz, delivery, None);
        if let Err(broken) = kept(&flight, &SQUARE, bound) {
            panic!("at {rate_hz} Hz, {delivery:?}: {broken}");
        }
        measured(&flight);
        for fault in FAULTS {
            let faulted = square_flight(rate_hz, delivery, Some(fault));
            assert!(kept(&faulted, &SQUARE, bound).is_err(), "at {rate_hz} Hz, {delivery:?}, {fault:?}");
        }
    }
}
