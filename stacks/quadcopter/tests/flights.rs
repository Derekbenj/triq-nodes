//! A quadcopter on its own state, flown as plain structs in one loop: the reference multirotor
//! on the free rigid body over flat ground, and the planner, path manager, trajectory follower
//! and cascade, each with the settings `quadcopter_truth` gives it (`tests/support/plain.rs`).
//! The same quadcopter on its own estimate, as `quadcopter` puts it together, is flown last, below
//! "On its estimate".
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

use glam::{DQuat, DVec3, EulerRot};
use plain::{Delivery, FAULTS, Fault, Flight, Moment, Mutation, Sensing, Told, fly, fly_on_estimate};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use triq_algorithm_path_managers::Action;
use triq_algorithm_path_planners::WaypointSettings;
use triq_message_types::Wrench;
use triq_message_types::phases::{
    FLYING, HOLDING, LANDED, LANDING, RETURNING, TAKEOFF_HOLDING, TAKING_OFF, name as phase_name,
};
use triq_models::earth::Origin;
use triq_models::multirotor::{self, allocation::Allocation, rotor};
use triq_stack_quadcopter::Quadcopter;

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
    /// The time of its last moment.
    until: f64,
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
        let staying = |from| Stay { phase, from, until: moment.time, place, off, heading };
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
    within_limits(&flight.moments)?;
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
fn within_limits(moments: &[Moment]) -> Result<(), String> {
    let quadcopter = Quadcopter::default();
    let (model, most) = (quadcopter.body.model, quadcopter.cascade.max_torque);
    let allocation = Allocation::new(&model)?;
    for moment in moments {
        let tilt = (moment.body.attitude * DVec3::Z).z.clamp(-1.0, 1.0).acos().to_degrees();
        if tilt >= TILT {
            return Err(format!("it tilted {tilt:.2}° at {} s", moment.time));
        }
        let Some(wrench) = moment.wrench else { continue };
        // The most torque the cascade gives about each of the body's axes: 10, 10 and 0.39 N m.
        if wrench.torque.iter().zip(most).any(|(torque, most)| torque.abs() >= most) {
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

/// When a flight said it had `LANDED`, if what follows is as it takes two to end a flight: the body
/// on the ground and still then, its centre half its height up; from then on every trajectory
/// saying it has landed, at rest at the down `depth` gives for its time, beneath it; the follower letting go
/// once it sees the ground carry the vehicle, no more than `seeing` seconds later, its last command
/// that is valid and the cascade's last wrench answering the estimate of `LANDED` or the step before
/// it, or up to two steps after where a node or the estimate is a step late (`dt` is a step), and
/// nothing after; and the rotors, which the body turns on the last wrench for its 0.25 s, under
/// 0.01 rad/s half a second after that, and at rest on the ground to the end. What comes back is
/// when it landed and when it was let go.
fn let_go(flight: &Flight, depth: impl Fn(f64) -> f64, seeing: f64, dt: f64) -> Result<(f64, f64), String> {
    let said = |moment: &&Moment| moment.navigation.is_some_and(|n| n.phase == LANDED);
    let Some(landed) = flight.moments.iter().find(said) else { return Err("it never landed".into()) };
    let resting = -Quadcopter::default().body.model.size[2] / 2.0;
    let on_the_ground = |moment: &Moment| moment.body.position.z == resting && moment.body.velocity == DVec3::ZERO;
    if !on_the_ground(landed) {
        return Err(format!("it said it had landed at {} s with its body at {:?}", landed.time, landed.body));
    }
    let after = flight.moments.iter().filter(|moment| moment.time >= landed.time);
    for moment in after.clone() {
        let Some(trajectory) = moment.trajectory.filter(|trajectory| trajectory.landed) else {
            return Err(format!("at {} s it sent {:?}, not that it has landed", moment.time, moment.trajectory));
        };
        let [_, _, down] = trajectory.position;
        if (down - depth(moment.time)).abs() > 1e-9 || trajectory.velocity != [0.0; 3] || !on_the_ground(moment) {
            return Err(format!("at {} s it sent {trajectory:?} for its body at {:?}", moment.time, moment.body));
        }
    }
    let last = |sent: fn(&Moment) -> bool| flight.moments.iter().rev().find(|m| sent(m)).map_or(f64::NAN, |m| m.time);
    let (command, wrench) = (last(|m| m.command.is_some_and(|c| c.valid)), last(|m| m.wrench.is_some()));
    if !(landed.time - 1.5 * dt..=landed.time + seeing + 2.5 * dt).contains(&command) || wrench != command {
        return Err(format!(
            "its last command was at {command} s and its last wrench at {wrench}, landed at {} s",
            landed.time
        ));
    }
    let mut stopped = flight.moments.iter().filter(|moment| moment.time >= wrench + 0.75);
    if let Some(moment) = stopped.find(|moment| moment.rotors.iter().any(|speed| *speed > 0.01)) {
        return Err(format!("its rotors still turn at {:?} rad/s at {} s", moment.rotors, moment.time));
    }
    Ok((landed.time, wrench))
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
    // From then on it is as `let_go` says: the follower, which has pressed it onto the ground since
    // it touched, sees the ground carry it and lets go at once.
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
        let (landed, _) = let_go(flight, |_| Quadcopter::default().manager.landing_depth, 0.0, dt)?;
        if (landed - touched - 1.361).abs() > 0.05 {
            return Err(format!("it landed at {landed} s, not 1.361 s after it touched down at {touched} s"));
        }
        let end = flight.moments.last().expect("it flew").body;
        if end.position.truncate().length() > HELD {
            return Err(format!("it ended at {:?}, not on the ground beneath its hold", end.position));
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

// On its estimate.
//
// The same quadcopter as `quadcopter` puts it together: its IMU, receiver, barometer and
// magnetometer on the body's mount, its estimator, and the stack hearing the estimate, every node
// with the settings the group gives it (`plain::fly_on_estimate`). The manager is told that its
// body starts where it rests on the ground, and measures every height from there: what its
// estimate's height is off by where it starts, metres, as its receiver's altitude is, is taken
// out, and let go of over the estimator's memory of it, 3038 s. Its heights are its own raised
// by the margin M, four deviations of how far the estimate's height strays from what is so
// expected of it in a flight of ten minutes, 4 × 1.691 = 6.76 m at the defaults
// (`Quadcopter::height_margin`): it takes off to 8.76 m, holds and flies no lower than 7.26 m,
// and lands to 7.26 m below the ground.
//
// The estimate's north and east are the receiver's account of where the vehicle is, and wander
// as the receiver's slow error does, of deviation σ = 1.5575 m and time constant τ = 1100 s, at
// σ·√(2/τ) = 0.0664 m/√s on each axis. Its down is what the estimator makes of the barometer and
// the receiver's altitude together, whose errors wander too: the barometer's bias at 1 Pa/√s over
// the air's 10.493 Pa/m at the origin, 0.0953 m/√s, and the receiver's vertical error at
// 2.9666·√(2/1100) = 0.1265 m/√s; weighed as their variances say, 1/√(1/0.0953² + 1/0.1265²) =
// 0.0761 m/√s. The follower holds the estimate on its reference with a position loop, kp and kd,
// through the estimate's velocity, which does not wander; so a wander n of density q leaves the
// estimate off by n·(s² + kd·s)/(s² + kd·s + kp), whose variance is q²·(1/(2·kd) + kd/(2·kp)).
// Across, kp = 1.5 and kd = 1: 0.0606 m on each axis; down, kp = 4 and kd = 3.5: 0.058 m;
// together a deviation of 0.103 m.

/// The seeds each flight on its estimate is flown with, all four sensors of a flight the same
/// one, as a group gives them. Each seed draws the receiver's slow error once, so sixteen are
/// sixteen draws of what puts the truth off its reference; and tens of thousands of each noise,
/// which the bounds on the estimate's own tracking are of. Seed 5 draws an altitude 10.97 m low,
/// 3.7 deviations, which the manager takes out with the rest. What the margin is for, an
/// estimate whose height has moved M since the manager learned where its body stood, no seed
/// flies in these minutes: the flights with the height's error forced fly its two ends.
const SEEDS: u64 = 16;

/// How far the estimate may be from its reference from the moment it begins to take off: the
/// stack's own tracking, 0.21 m along a leg of 8 m or more by the linear system above, and three
/// deviations of what the estimate's wander leaves, 3 × 0.103 m.
const IN_THE_AIR: f64 = 0.55;

/// How long it may stand on the ground once its takeoff has begun, in seconds. The takeoff is
/// where its estimate has it while it is still, and rises as its leg does; it leaves the ground
/// once it is asked for some half a newton more than its weight, which is when the leg has risen
/// a centimetre or two above it, sooner on a shorter leg, which starts less gently. Measured from
/// where the estimate had been when the takeoff began, it stood up to 13.3 s; and before a
/// takeoff was raised again to a vehicle that had come to rest again, one seed here was set down
/// again and stood 7.9 of its first 10.4 s.
const STANDS: f64 = 4.0;

/// How far the estimate may be from where it stays by the end of a stay: three deviations of the
/// wander, 0.31 m, and the 5 cm the flights on the truth stay within. Flown: 0.23 m at the most.
const STAYED: f64 = 0.4;

/// How far the truth may be from its reference, which is for the estimate as it reads:
/// `IN_THE_AIR`, and three deviations of the receiver's slow error on north and east and four of
/// its altitude's, √(2·(3 × 1.5575)² + (4 × 2.9666)²) = 13.59 m.
const SENSED: f64 = 14.2;

/// How far the estimate's height may be, against the truth, from what the manager takes it to
/// be off by, by the end of a stay: three deviations of how far it strays in the three minutes
/// the longest of these flights is in the air, 3 × 1.0 m.
const MOVED: f64 = 3.0;

/// The fastest it touches down on its estimate, in metres a second: its landing's 0.4 m/s at most,
/// and three deviations of how fast the truth moves up and down as it holds its wandering estimate
/// on its reference, 0.075 m/s on sixteen seeds held for two minutes at one place on ROScopter's
/// own estimator, which wanders the more. Flown: 0.51 m/s at the most.
const TOUCHDOWN: f64 = 0.62;

/// What the reference quadcopter weighs, in newtons: 3.5 kg under 9.81 m/s².
const WEIGHT: f64 = 3.5 * 9.81;

/// The least height above the true ground once it has taken off: the manager's least, 7.26 m,
/// less M, less three deviations of the height's wander, 3 × 0.058 m, and a little.
const LOWEST: f64 = 0.25;

/// What the sensors allow the estimate of a quadcopter standing still, four deviations of each:
/// north and east, the receiver's slow error, 4 × 1.5575 m; down, the receiver's vertical error,
/// 4 × 2.9666 = 11.87 m; velocity, a fix's, 4 × 0.0031623·√10 m/s; tilt, the
/// accelerometer's bias, which the estimator has no state for and takes for tilt, at most its
/// range over g, 0.05/9.81, and four deviations of the start's own, √(0.01²/1 + 2·0.01²/1)/9.81 =
/// 1.77 mrad over a window of a second; yaw, what that tilt makes of the compass, tan 65.23° times
/// it, and four of the start's heading, 3.0 mrad (the estimators' README, "Finding itself").
const STANDING: [f64; 5] = [6.23, 11.87, 0.04, 0.0122, 0.0384];

/// The square of 10 m at the least height `quadcopter`'s manager flies at on its estimate, facing
/// north, each corner held 5 s: the first 10 m north of where it takes off, and the last above it.
fn square_on_estimate(quadcopter: &Quadcopter) -> Vec<WaypointSettings> {
    let least = quadcopter.manager_on_estimate().expect("the quadcopter's sensors give a margin").min_height;
    let corners = [[10.0, 0.0], [10.0, 10.0], [0.0, 10.0], [0.0, 0.0]];
    corners.map(|[north, east]| waypoint([north, east, -least], 0.0, 5.0)).to_vec()
}

/// The margin of the group's quadcopter: 6.76 m.
fn margin() -> f64 {
    Quadcopter::default().height_margin().expect("the group's sensors give a margin")
}

/// Each seed, and the height's error forced to each end of ±M, with the manager not told of it.
fn sensings(mutation: Option<Mutation>) -> Vec<Sensing> {
    let seeds = (0..SEEDS).map(|seed| Sensing { seed, mutation, ..Sensing::default() });
    let forced =
        [margin(), -margin()].map(|error| Sensing { height_error: Some(error), mutation, ..Sensing::default() });
    seeds.chain(forced).collect()
}

/// `check` of a flight of each of `sensings`, flown by `flight`, a few at once, as each flight
/// holds some tens of megabytes: what each kept, or why not.
fn each_flown(
    sensings: &[Sensing],
    flight: impl Fn(Sensing) -> Flight + Sync,
    check: impl Fn(&Flight, Sensing) -> Result<(), String> + Sync,
) -> Vec<Result<(), String>> {
    let (flight, check) = (&flight, &check);
    let mut kept = Vec::new();
    for chunk in sensings.chunks(4) {
        std::thread::scope(|scope| {
            let flying: Vec<_> = chunk
                .iter()
                .map(|sensing| {
                    scope.spawn(move || {
                        let flown = flight(*sensing);
                        let kept = check(&flown, *sensing);
                        if kept.is_ok() {
                            measured_on_estimate(&flown, *sensing);
                        }
                        kept.map_err(|why| format!("{sensing:?}: {why}"))
                    })
                })
                .collect();
            kept.extend(flying.into_iter().map(|flown| flown.join().expect("a flight does not panic")));
        });
    }
    kept
}

/// Every flight of `sensings` keeps what `check` asks.
fn all_kept(kept: Vec<Result<(), String>>) {
    let broken: Vec<String> = kept.into_iter().filter_map(Result::err).collect();
    assert!(broken.is_empty(), "{}", broken.join("\n"));
}

/// How far down of the truth the path manager takes the estimate of `time` to be: what the first
/// was, less what it has let go of since over its memory, where it is told where its body starts,
/// as the group tells it; nothing where the height's error is forced, and it is told nothing.
fn learned(flight: &Flight, sensing: Sensing, time: f64) -> f64 {
    let first = flight.moments.iter().find(|moment| moment.estimate.is_some());
    let Some((first, (_, error))) = first.and_then(|first| Some((first, estimate_of(first)?))) else { return 0.0 };
    let memory = Quadcopter::default().manager_on_estimate().ok().and_then(|manager| manager.start_memory);
    let kept = memory.map_or(1.0, |memory| (-(time - first.time) / memory).exp());
    if sensing.height_error.is_some() { 0.0 } else { error.z * kept }
}

/// The estimate a moment heard, and how far it was from the truth, north, east and down.
fn estimate_of(moment: &Moment) -> Option<(DVec3, DVec3)> {
    let estimate = DVec3::from_array(moment.estimate?.position);
    Some((estimate, estimate - moment.body.position))
}

/// What a flight on its estimate promises: the phases it was told to go through, nothing refused
/// and no limit reached; over the whole flight the truth within `SENSED` of its reference; once it
/// has taken off, from when it first flies, the estimate within `IN_THE_AIR` of it, and the truth
/// never lower than `LOWEST` above the ground; and at the end of each stay the estimate within
/// `STAYED` of where it stays, and, with the height's error forced, the truth that far below it as
/// well, within `STAYED`; on a seed, the estimate's height no further from the truth than it was
/// when the manager learned where its body stood, give or take `MOVED`, so that the truth is as
/// high above the ground as the mission asked, give or take that.
fn kept_on_estimate(flight: &Flight, expected: &[(u32, i32)], sensing: Sensing) -> Result<(), String> {
    within_limits(&flight.moments)?;
    let seen = phases(flight);
    if seen != expected {
        return Err(format!("its phases were {:?}, not {:?}", named(&seen), named(expected)));
    }
    if let Some(refused) = flight.refused.first() {
        return Err(format!("a node refused: {refused}"));
    }
    let (mut began, mut flying) = (None, false);
    for moment in &flight.moments {
        let (Some(trajectory), Some((estimate, _))) = (moment.trajectory, estimate_of(moment)) else { continue };
        let reference = DVec3::from_array(trajectory.position);
        let (truth, time) = (moment.body.position, moment.time);
        if (truth - reference).length() > SENSED {
            return Err(format!(
                "at {time} s the truth {truth} was more than {SENSED} m from its reference {reference}"
            ));
        }
        flying |= moment.navigation.is_some_and(|navigation| navigation.phase == FLYING);
        let began = *began.get_or_insert(time);
        if (estimate - reference).length() > IN_THE_AIR {
            return Err(format!("at {time} s its estimate {estimate} was more than {IN_THE_AIR} m from {reference}"));
        }
        // Its centre rests 0.1 m up.
        if time > began + STANDS && !flying && -truth.z < 0.101 {
            return Err(format!("at {time} s it still stood on the ground, its takeoff begun at {began} s"));
        }
        if flying && -truth.z < LOWEST {
            return Err(format!("at {time} s it was {} m above the ground, lower than {LOWEST} m", -truth.z));
        }
    }
    for stay in stays(flight) {
        let end = flight.moments.iter().find(|moment| moment.time == stay.until);
        let Some((estimate, error)) = end.and_then(estimate_of) else { continue };
        if (estimate - stay.place).length() > STAYED {
            return Err(format!("its estimate was {estimate} at the end of {stay:?}"));
        }
        let forced = sensing.height_error.map(|height| (-error.z - height).abs());
        if forced.is_some_and(|off| off > STAYED) {
            return Err(format!("the truth was {} m below its estimate at the end of {stay:?}", -error.z));
        }
        let moved = (error.z - learned(flight, sensing, stay.until)).abs();
        if sensing.height_error.is_none() && moved > MOVED {
            return Err(format!("its estimate's height had moved {moved} m against the truth by the end of {stay:?}"));
        }
    }
    Ok(())
}

/// What a flight on its estimate measured, to read with `--nocapture`: the most its estimate was
/// off its reference while it took off and once it flew, how long it stood on the ground once its
/// takeoff began, the most the truth was off its reference and the least it was above the ground
/// once it flew, how far its estimate was from where it stayed and the truth below its estimate at
/// the ends of its stays, and how hard its rotors worked to hold it at its last stay.
fn measured_on_estimate(flight: &Flight, sensing: Sensing) {
    let taking_off = |moment: &&Moment| moment.navigation.is_some_and(|navigation| navigation.phase == TAKING_OFF);
    let began = flight.moments.iter().find(taking_off).map_or(0.0, |moment| moment.time);
    let rose = flight.moments.iter().find(|moment| moment.body.position.z < -0.101).map_or(0.0, |moment| moment.time);
    let off = |moment: &Moment, from: DVec3| match moment.trajectory {
        Some(trajectory) => (from - DVec3::from_array(trajectory.position)).length(),
        None => 0.0,
    };
    let estimated = |moment: &Moment| estimate_of(moment).map_or(0.0, |(estimate, _)| off(moment, estimate));
    let first = flight.moments.iter().position(|moment| moment.navigation.is_some_and(|n| n.phase == FLYING));
    let (takeoff, flown) = flight.moments.split_at(first.unwrap_or(flight.moments.len()));
    let most = |moments: &[Moment], of: &dyn Fn(&Moment) -> f64| moments.iter().map(of).fold(0.0, f64::max);
    let lowest = flown.iter().map(|moment| -moment.body.position.z).fold(f64::INFINITY, f64::min);
    let ends: Vec<(f64, f64)> = stays(flight)
        .iter()
        .filter_map(|stay| {
            let end = flight.moments.iter().find(|moment| moment.time == stay.until)?;
            estimate_of(end).map(|(estimate, error)| ((estimate - stay.place).length(), -error.z))
        })
        .collect();
    let stayed = ends.iter().map(|(off, _)| *off).fold(0.0, f64::max);
    let below = ends.iter().map(|(_, below)| *below);
    let (least, most_below) =
        below.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), below| (a.min(below), b.max(below)));
    let end = flight.moments.last().map_or(0.0, |moment| moment.time);
    let wrenches: Vec<Wrench> = flight.moments.iter().filter(|m| m.time > end - 4.0).filter_map(|m| m.wrench).collect();
    let deviation = |of: fn(&Wrench) -> f64| {
        let mean = wrenches.iter().map(of).sum::<f64>() / wrenches.len() as f64;
        (wrenches.iter().map(|wrench| (of(wrench) - mean).powi(2)).sum::<f64>() / wrenches.len() as f64).sqrt()
    };
    println!(
        "{sensing:?}: off its reference {:.3} m taking off, standing {:.2} s of it, {:.3} m once flying; the truth \
         off it {:.3} m, {:.3} m up at the least once flying; at the ends of its stays its estimate {stayed:.3} m from \
         where it stays, the truth {least:.3} to {most_below:.3} m below it; in its last 4 s the thrust's deviation \
         {:.3} N, the torques' {:.4}, {:.4}, {:.4} N m",
        most(takeoff, &estimated),
        rose - began,
        most(flown, &estimated),
        most(&flight.moments, &|moment| off(moment, moment.body.position)),
        lowest,
        deviation(|wrench| wrench.force[2]),
        deviation(|wrench| wrench.torque[0]),
        deviation(|wrench| wrench.torque[1]),
        deviation(|wrench| wrench.torque[2]),
    );
}

/// The yaw, pitch and roll of an attitude.
fn angles(attitude: DQuat) -> (f64, f64, f64) {
    attitude.to_euler(EulerRot::ZYX)
}

#[test]
fn standing_on_its_estimate_it_finds_itself_in_a_second_within_what_its_sensors_allow_and_nothing_turns_its_rotors() {
    // The estimator's window begins with the first fix, at the first mounts, and ends with the
    // first fix after 100 pressures, of 0 s to 0.99 s at 100 Hz: the fix of 1 s, at whose IMU
    // reading it starts.
    let check = |flight: &Flight, _| -> Result<(), String> {
        let start = flight.moments[0].body;
        let mut found = None;
        for moment in &flight.moments {
            let sent = (moment.trajectory, moment.navigation, moment.command, moment.wrench);
            if sent != (None, None, None, None) || moment.rotors.iter().any(|speed| *speed != 0.0) {
                return Err(format!(
                    "at {} s something reached its rotors: {sent:?}, {:?}",
                    moment.time, moment.rotors
                ));
            }
            if moment.body != start {
                return Err(format!("at {} s it moved: {:?}", moment.time, moment.body));
            }
            let located = moment.status.is_some_and(|status| status.located);
            if located != moment.estimate.is_some() {
                return Err(format!(
                    "at {} s it says it is located {located} with an estimate {:?}",
                    moment.time, moment.estimate
                ));
            }
            let Some(estimate) = moment.estimate else { continue };
            found.get_or_insert(moment.time);
            let (_, error) = estimate_of(moment).expect("there is an estimate");
            let velocity = (DVec3::from_array(estimate.velocity) - start.velocity).abs().max_element();
            let (yaw, pitch, roll) = angles(DQuat::from_array(estimate.attitude));
            let (true_yaw, ..) = angles(start.attitude);
            let tilt = roll.abs().max(pitch.abs());
            let errors = [error.x.abs().max(error.y.abs()), error.z.abs(), velocity, tilt, turned_off(yaw, true_yaw)];
            if let Some((state, (error, allowed))) =
                errors.iter().zip(STANDING).enumerate().find(|(_, (error, allowed))| *error > allowed)
            {
                let named = ["north or east", "down", "velocity", "tilt", "yaw"][state];
                return Err(format!("at {} s its {named} was {error} off, more than {allowed}", moment.time));
            }
        }
        match found {
            Some(time) if (time - 1.0).abs() < 1e-9 => Ok(()),
            found => Err(format!("it found itself at {found:?} s, not at 1 s")),
        }
    };
    let standing =
        |sensing| fly_on_estimate(&Quadcopter::default(), RATE, Delivery::ON_TIME, sensing, 10.0, |_, _| None);
    all_kept(each_flown(&sensings(None)[..SEEDS as usize], standing, check));
}

#[test]
fn on_its_estimate_given_a_square_before_it_has_found_itself_it_takes_off_flies_it_and_holds_at_each_corner() {
    // Given at 0 s, the mission is heard and kept; the manager is silent until the first estimate,
    // at 1 s, and takes off from there: told that it stands on the ground, it climbs the 8.7 m to
    // 8.76 m up at 0.5 m/s, in 32 s, holds 1 s, and flies the corners at 7.26 m, whatever its
    // estimate's height is off by. With that forced to read M low and the manager not told, it
    // climbs 15.4 m, in 58 s, and has held at the last corner before the 160 s are up.
    let square = |sensing| {
        let mut told = Some(Told::Mission(square_on_estimate(&Quadcopter::default())));
        fly_on_estimate(&Quadcopter::default(), RATE, Delivery::ON_TIME, sensing, 160.0, move |_, _| told.take())
    };
    let check = |flight: &Flight, sensing| kept_on_estimate(flight, &SQUARE, sensing);
    all_kept(each_flown(&sensings(None), square, check));
    // Hearing the body's own state, it holds at the corners themselves, and not as far off them as
    // its estimate's height is forced to be.
    let truth = sensings(Some(Mutation::HearsTheTruth));
    let kept = each_flown(&truth[SEEDS as usize..], square, check);
    assert!(kept.iter().all(Result::is_err), "hearing the truth, {kept:?}");
    // Not told where its body starts, the manager takes the estimate's height as it is: on the
    // seed whose altitude reads 11 m high it is higher than it takes off to, and is sent down to
    // its first corner with no takeoff.
    let untold = sensings(Some(Mutation::UntoldStart));
    let kept = each_flown(&untold[5..6], square, check);
    assert!(kept.iter().all(Result::is_err), "not told where its body starts, {kept:?}");
}

#[test]
fn on_its_estimate_told_to_return_in_mid_leg_it_turns_for_home_then_holds_where_it_is_told_and_goes_on() {
    // As on the truth: 1.5 s into the leg to the second corner it is told to return, 3.5 s into
    // its return to hold, and 8 s into that hold to go on. Held at the least height, lower than
    // the height it takes off to, it sets off again as it does from the ground: it climbs 1.5 m
    // to that height, holds 1 s, and flies on, as the manager's README says.
    let actions = |sensing| {
        let told = script(vec![
            cue(None, 0.0, Told::Mission(square_on_estimate(&Quadcopter::default()))),
            cue(Some((FLYING, 1)), 1.5, Told::Action(Action::Return)),
            cue(Some((RETURNING, -1)), 3.5, Told::Action(Action::Hold)),
            cue(Some((HOLDING, -1)), 8.0, Told::Action(Action::GoOn)),
        ]);
        fly_on_estimate(&Quadcopter::default(), RATE, Delivery::ON_TIME, sensing, 170.0, told)
    };
    let returned = [(RETURNING, -1), (HOLDING, -1), (TAKING_OFF, -1), (TAKEOFF_HOLDING, -1), (FLYING, 1), (HOLDING, 1)];
    let expected = [&SQUARE[..5], &returned, &SQUARE[6..]].concat();
    let check = |flight: &Flight, sensing| -> Result<(), String> {
        kept_on_estimate(flight, &expected, sensing)?;
        let told = |phase: (u32, i32)| {
            let moment = flight.moments.iter().find(|m| m.navigation.is_some_and(|n| (n.phase, n.waypoint) == phase));
            moment.and_then(|moment| moment.trajectory).map(|trajectory| DVec3::from_array(trajectory.position))
        };
        let held = stays(flight).into_iter().find(|stay| stay.phase == (HOLDING, -1)).map(|stay| stay.place);
        let places = [told((RETURNING, -1)), told((HOLDING, -1)), held];
        let [returned, holding, stayed] = places.map(|place| place.map_or(f64::NAN, |place| place.truncate().length()));
        if returned > holding && holding > stayed {
            Ok(())
        } else {
            Err(format!(
                "told to return at {:?}, told to hold at {:?}, it held at {:?}",
                places[0], places[1], places[2]
            ))
        }
    };
    all_kept(each_flown(&sensings(None), actions, check));
}

#[test]
fn on_its_estimate_a_mission_lower_than_its_estimate_can_be_trusted_to_is_refused_and_it_stands() {
    // A waypoint 2 m up, the path manager's own takeoff height: on an estimate whose height may
    // stray 6.76 m in a flight, that may come to be under the ground. The manager refuses it, as
    // lower than its least height of 7.26 m, and nothing flies. With the manager's own heights it
    // is taken, and flown.
    let low = |sensing| {
        let mut told = Some(Told::Mission(vec![waypoint([5.0, 0.0, -2.0], 0.0, 0.0)]));
        fly_on_estimate(&Quadcopter::default(), RATE, Delivery::ON_TIME, sensing, 5.0, move |_, _| told.take())
    };
    let check = |flight: &Flight, _| -> Result<(), String> {
        let refused = flight.refused.iter().all(|said| said.contains("waypoint 0 is 2 m above the ground"));
        if flight.refused.is_empty() || !refused {
            return Err(format!("it was not refused as too low: {:?}", flight.refused));
        }
        match flight.moments.iter().find(|moment| moment.wrench.is_some() || moment.trajectory.is_some()) {
            Some(moment) => Err(format!("at {} s it flew", moment.time)),
            None => Ok(()),
        }
    };
    let forced = |mutation| sensings(mutation).split_off(SEEDS as usize);
    all_kept(each_flown(&forced(None), low, check));
    let kept = each_flown(&forced(Some(Mutation::ManagersHeights)), low, check);
    assert!(kept.iter().all(Result::is_err), "with the manager's own heights, {kept:?}");
}

#[test]
fn on_its_estimate_a_quadcopter_whose_sensors_are_elsewhere_flies_as_its_estimator_is_told_they_are() {
    // Its sensors 0.01° north and east of the default origin, 1.1 km away, 100 m higher, and two
    // and a half years later: the estimator is given the same, and it flies the square there as at
    // the default origin. Given its own default origin, its estimate is 1.1 km and 100 m off.
    let mut elsewhere = Quadcopter::default();
    let Origin { latitude, longitude, altitude } = elsewhere.gnss.origin;
    let origin = Origin { latitude: latitude + 0.01, longitude: longitude + 0.01, altitude: altitude + 100.0 };
    (elsewhere.gnss.origin, elsewhere.barometer.origin, elsewhere.magnetometer.origin) = (origin, origin, origin);
    elsewhere.magnetometer.date = 2027.5;
    let square = |sensing| {
        let mut told = Some(Told::Mission(square_on_estimate(&elsewhere)));
        fly_on_estimate(&elsewhere, RATE, Delivery::ON_TIME, sensing, 150.0, move |_, _| told.take())
    };
    let check = |flight: &Flight, sensing| kept_on_estimate(flight, &SQUARE, sensing);
    let some = |mutation| sensings(mutation)[..4].to_vec();
    all_kept(each_flown(&some(None), square, check));
    let kept = each_flown(&some(Some(Mutation::EstimatorsOrigin)), square, check);
    assert!(kept.iter().all(Result::is_err), "with the estimator's own origin, {kept:?}");
}

#[test]
fn on_its_estimate_told_to_land_it_touches_down_lands_only_once_it_stands_and_its_rotors_stop() {
    // A waypoint above where it took off, at the least height, held until it is told to land, 5 s
    // into its hold. Its landing is a quintic leg from 7.26 m above where it stood to 7.26 m under
    // it, 14.52 m at no more than 0.4 m/s, in 1.875 × 14.52/0.4 = 68.1 s. On a seed its estimate's
    // height has moved a few tenths of a metre since it stood, and it touches about half way down
    // the leg, where the leg is fastest. With the error forced and the manager not told of it, the
    // body's centre, which rests 0.1 m up, reads 0.1 m up plus the error: read M high, it
    // touches 0.40 m into the leg, near its start, and sits on the ground while its reference comes
    // down another 14 m; it is `LANDED` once its reference is on the ground, half way, 34.0 s in,
    // and it has stood still a second. Read M low, it touches 0.6 m from the leg's end, going as
    // the leg does there, 0.10 m/s, and is `LANDED` a second after it stops; its follower, which
    // sees the ground carry it only once its reference is under it, lets go a second after that at
    // most. Either way it touches no faster than `TOUCHDOWN`.
    let least = Quadcopter::default().manager_on_estimate().expect("the group's sensors give a margin");
    let mission = vec![WaypointSettings {
        position: [0.0, 0.0, -least.min_height],
        hold_forever: true,
        ..WaypointSettings::default()
    }];
    let landing = |sensing| {
        let told = script(vec![
            cue(None, 0.0, Told::Mission(mission.clone())),
            cue(Some((HOLDING, 0)), 5.0, Told::Action(Action::Land)),
        ]);
        fly_on_estimate(&Quadcopter::default(), RATE, Delivery::ON_TIME, sensing, 260.0, told)
    };
    let leg = 1.875 * 2.0 * least.landing_depth / least.landing_speed;
    let check = |flight: &Flight, sensing: Sensing| -> Result<(), String> {
        let expected =
            [(TAKING_OFF, -1), (TAKEOFF_HOLDING, -1), (FLYING, 0), (HOLDING, 0), (LANDING, -1), (LANDED, -1)];
        let seen = phases(flight);
        if seen != expected {
            return Err(format!("its phases were {:?}, not {:?}", named(&seen), named(&expected)));
        }
        if let Some(refused) = flight.refused.first() {
            return Err(format!("a node refused: {refused}"));
        }
        let told =
            flight.moments.iter().find(|m| m.navigation.is_some_and(|n| n.phase == LANDING)).map_or(0.0, |m| m.time);
        let Some(&(touched, speed)) = flight.touchdowns.iter().find(|(time, _)| *time > told) else {
            return Err("it never touched down".into());
        };
        if speed > TOUCHDOWN {
            return Err(format!("it touched down at {speed:.4} m/s, faster than {TOUCHDOWN} m/s"));
        }
        // No limit is reached in the air. The step it touches in puts it level at once, a turn of
        // some hundredths of a radian in 2.5 ms, which its IMU reads, and its cascade answers.
        let aloft = flight.moments.iter().position(|moment| moment.time >= touched);
        within_limits(&flight.moments[..aloft.unwrap_or(flight.moments.len())])?;
        // What it sends is for the estimate as it reads: under the ground by its landing's depth,
        // and by what the manager takes the estimate to be off by then.
        let depth = |time: f64| least.landing_depth + learned(flight, sensing, time);
        let (landed, let_go_at) = let_go(flight, depth, least.settle_seconds, 1.0 / RATE)?;
        let sat = landed - touched;
        if !(least.settle_seconds..=leg / 2.0 + least.settle_seconds).contains(&sat) {
            return Err(format!("it sat on the ground for {sat} s before it landed"));
        }
        // On the ground until it was let go, what it asked of its rotors: never what would lift it.
        let sitting = flight.moments.iter().filter(|moment| (touched..let_go_at).contains(&moment.time));
        let thrust = sitting.filter_map(|moment| moment.wrench).map(|wrench| -wrench.force[2]);
        let thrust: Vec<f64> = thrust.collect();
        let mean = thrust.iter().sum::<f64>() / thrust.len() as f64;
        let (least_thrust, most_thrust) =
            thrust.iter().fold((f64::INFINITY, 0.0_f64), |(a, b), thrust| (a.min(*thrust), b.max(*thrust)));
        if most_thrust >= WEIGHT {
            return Err(format!("sitting on the ground it asked for {most_thrust} N, as much as it weighs"));
        }
        println!(
            "{sensing:?}: touched down at {speed:.3} m/s {:.2} s after it was told to land, sat {sat:.2} s with \
             its rotors pushing {least_thrust:.2} to {most_thrust:.2} N, {mean:.2} N on the whole, landed {:.2} s after it was told, and \
             was let go {:.3} s after that",
            touched - told,
            landed - told,
            let_go_at - landed
        );
        Ok(())
    };
    all_kept(each_flown(&sensings(None), landing, check));
}

#[test]
fn on_its_estimate_a_quadcopter_half_as_heavy_again_in_its_bodys_model_alone_flies_the_square() {
    // The body's model is the one description of the airframe. Carrying 1.75 kg more at its centre,
    // said there and nowhere else, the follower and the cascade are given 5.25 kg and fly the square
    // within the bounds the reference keeps. Left with the reference's 3.5 kg it never leaves the
    // ground: the most its cascade then asks is 3.5 × 9.81 × 0.85/0.65 = 44.9 N, and it weighs
    // 51.5 N (tried: its estimate is 12 m and more from its reference on every seed).
    let heavy = || {
        let mut quadcopter = Quadcopter::default();
        quadcopter.body.model.mass = 5.25;
        quadcopter
    };
    let square = |sensing| {
        let mut told = Some(Told::Mission(square_on_estimate(&heavy())));
        fly_on_estimate(&heavy(), RATE, Delivery::ON_TIME, sensing, 150.0, move |_, _| told.take())
    };
    let check = |flight: &Flight, sensing| kept_on_estimate(flight, &SQUARE, sensing);
    all_kept(each_flown(&sensings(None)[..4], square, check));
}

#[test]
fn with_roscopters_own_estimator_in_the_groups_place_it_flies_the_square_and_lands() {
    // The estimators crate's other kind, ROScopter's own, has the same ports and settings as the
    // group's, and a person may put it where the group's stands with the triq tool. Given what the
    // group gives its own, it flies the square within the bounds the group's keeps, and then, told
    // to land, touches down no faster than the group's may, is `LANDED`, and its rotors stop. It
    // is the other estimator: on the same seed its height differs from the group's by millimetres
    // and more, and by less than a metre, some minutes into a flight.
    let flown = |roscopters: bool| {
        move |sensing: Sensing| {
            let told = script(vec![
                cue(None, 0.0, Told::Mission(square_on_estimate(&Quadcopter::default()))),
                cue(Some((HOLDING, 3)), 2.0, Told::Action(Action::Land)),
            ]);
            let sensing = Sensing { roscopters, ..sensing };
            fly_on_estimate(&Quadcopter::default(), RATE, Delivery::ON_TIME, sensing, 320.0, told)
        }
    };
    let check = |flight: &Flight, _: Sensing| -> Result<(), String> {
        let mut expected = SQUARE.to_vec();
        expected.extend([(LANDING, -1), (LANDED, -1)]);
        let seen = phases(flight);
        if seen != expected {
            return Err(format!("its phases were {:?}, not {:?}", named(&seen), named(&expected)));
        }
        if let Some(refused) = flight.refused.first() {
            return Err(format!("a node refused: {refused}"));
        }
        let told =
            flight.moments.iter().find(|m| m.navigation.is_some_and(|n| n.phase == LANDING)).map_or(0.0, |m| m.time);
        let aloft: Vec<&Moment> = flight.moments.iter().take_while(|moment| moment.time < told).collect();
        for moment in &aloft {
            let (Some(trajectory), Some((estimate, _))) = (moment.trajectory, estimate_of(moment)) else { continue };
            let off = (estimate - DVec3::from_array(trajectory.position)).length();
            if off > IN_THE_AIR {
                return Err(format!("at {} s its estimate was {off} m from its reference", moment.time));
            }
        }
        let Some(&(_, speed)) = flight.touchdowns.iter().find(|(time, _)| *time > told) else {
            return Err("it never touched down".into());
        };
        if speed > TOUCHDOWN {
            return Err(format!("it touched down at {speed:.4} m/s, faster than {TOUCHDOWN} m/s"));
        }
        let last = flight.moments.last().expect("a flight has moments");
        let up = -last.body.position.z;
        if last.rotors.iter().any(|speed| *speed > 1.0) || up > 0.101 {
            return Err(format!("at the end it is {up} m up with its rotors at {:?}", last.rotors));
        }
        Ok(())
    };
    let seeds = &sensings(None)[..4];
    all_kept(each_flown(seeds, flown(true), check));
    // The same seed on each kind: the two estimates of its height, as it holds over the last corner.
    let height = |roscopters: bool| {
        let flight = flown(roscopters)(seeds[0]);
        let holding = flight.moments.iter().rfind(|m| m.navigation.is_some_and(|n| n.phase == HOLDING));
        estimate_of(holding.expect("it held")).expect("it has an estimate").0.z
    };
    let apart = (height(true) - height(false)).abs();
    assert!(apart > 1e-3 && apart < 1.0, "the two kinds' heights are {apart} m apart");
}
