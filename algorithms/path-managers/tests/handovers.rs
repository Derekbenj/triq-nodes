//! Nothing a route sends jumps, in position, velocity or yaw: across every hand-over from one
//! leg, brake or hold to the next, a new mission in mid-leg, each action in mid-leg and in
//! mid-brake, and a landing and a takeoff again, for every profile.
//!
//! The vehicle follows exactly what it is sent, so that it is in the air when the reference is,
//! and an estimate comes every millisecond. Between two of them nothing may move further than
//! the limits allow in a millisecond, with half as much again to spare for a brake's start,
//! which may pass a limit a little (see the crate's README): a jump of more than 3 mm, 3 mm/s or
//! 0.75 mrad fails.
use triq_algorithm_path_managers::{Action, Limits, Profile, Route, RouteSettings, SplineLimits};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

const LIMITS: Limits = Limits { max_speed: 2.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 0.5 };

const PROFILES: [Profile; 3] =
    [Profile::Quintic, Profile::Trapezoidal, Profile::Spline(SplineLimits { max_jerk: 20.0, max_snap: 100.0 })];

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

fn apart(one: [f64; 3], other: [f64; 3]) -> f64 {
    length(std::array::from_fn(|axis| other[axis] - one[axis]))
}

/// What the route is told in the middle of its flight.
enum Told {
    Mission,
    To(Action),
}

fn waypoint(position: [f64; 3], yaw: f64, hold_seconds: f64, hold_forever: bool) -> Waypoint {
    Waypoint { position, yaw, speed: 2.0, hold_seconds, hold_forever }
}

/// Each sample sent follows the one before it within what the limits allow in the time between.
/// A landed one, at rest where the vehicle landed, is not one to follow, and is passed over.
fn continuous(log: &[(f64, Trajectory)]) {
    let followed: Vec<(f64, Trajectory)> = log.iter().copied().filter(|(_, trajectory)| !trajectory.landed).collect();
    for pair in followed.windows(2) {
        let ((before, one), (after, other)) = (pair[0], pair[1]);
        let dt = after - before;
        let moved = apart(one.position, other.position);
        let sped = apart(one.velocity, other.velocity);
        let turned = (other.yaw - one.yaw).abs();
        assert!(moved <= 1.5 * LIMITS.max_speed * dt + 1e-9, "moved {moved} m from {before} to {after} s");
        assert!(
            sped <= 1.5 * LIMITS.max_acceleration * dt + 1e-9,
            "velocity jumped {sped} m/s from {before} to {after} s"
        );
        assert!(turned <= 1.5 * LIMITS.max_yaw_rate * dt + 1e-9, "turned {turned} rad from {before} to {after} s");
    }
}

#[test]
fn nothing_it_sends_jumps_whatever_it_is_told_and_whenever() {
    // The first mission repeats; the second, heard in mid-leg, does not, and its second waypoint
    // holds until told to go on. Its last turns across a half turn.
    let first = [waypoint([8.0, 0.0, -3.0], 1.0, 1.0, false), waypoint([8.0, 8.0, -3.0], 0.0, 0.5, false)];
    let second = [
        waypoint([-4.0, 2.0, -4.0], -1.0, 0.3, false),
        waypoint([-4.0, -4.0, -4.0], 3.0, 0.0, true),
        waypoint([2.0, -4.0, -3.0], -3.0, 0.0, false),
    ];
    for profile in PROFILES {
        let mut settings = RouteSettings { profile, limits: LIMITS, ..RouteSettings::default() };
        let mut route = Route::new(settings).unwrap();
        route.hear(&first, Mission { revision: 1, repeat: true }).unwrap();
        let mut vehicle = Motion::ORIGIN;
        let mut log = Vec::new();
        // What it said it was doing, and since when; which event is next, and when the last was.
        let (mut doing, mut since) = (None, 0.0);
        let (mut stage, mut last) = (0, 0.0);
        let mut speeds = Vec::new();
        for step in 0..=300_000 {
            let time = f64::from(step) / 1000.0;
            vehicle.time = time;
            let sent = route.step(&vehicle).unwrap();
            let now = sent.map(|(_, navigation): (Trajectory, Navigation)| (navigation.phase, navigation.waypoint));
            if now != doing {
                (doing, since) = (now, time);
            }
            if let Some((trajectory, _)) = sent {
                // It faces as it was sent, as its estimate says: a heading within half a turn.
                let half = trajectory.yaw / 2.0;
                (vehicle.position, vehicle.velocity) = (trajectory.position, trajectory.velocity);
                vehicle.attitude = [0.0, 0.0, half.sin(), half.cos()];
                log.push((time, trajectory));
            }
            let speed = sent.map_or(0.0, |(trajectory, _)| length(trajectory.velocity));
            let told = match stage {
                // In mid-leg to the first waypoint: a new mission. The spline is slow to start.
                0 if now == Some((phases::FLYING, 0)) && time - since >= 3.0 => Some(Told::Mission),
                // In mid-leg again; then in mid-brake; then in mid-leg; in mid-return; in mid-descent.
                // Each comes once the brake before it, up to 1.5 s from 2 m/s at 2 m/s², is over,
                // and the leg after it is under way: the landing, at 0.4 m/s, is slow to.
                1 if time - last >= 4.0 => Some(Told::To(Action::Hold)),
                2 if time - last >= 0.05 => Some(Told::To(Action::Fly)),
                3 if time - last >= 3.5 => Some(Told::To(Action::Return)),
                4 if time - last >= 3.5 => Some(Told::To(Action::Land)),
                5 if time - last >= 8.0 => Some(Told::To(Action::Fly)),
                // At rest: at the waypoint that holds until told, at the last, and on the ground.
                6 if now == Some((phases::HOLDING, 1)) && time - since >= 0.5 => Some(Told::To(Action::GoOn)),
                7 if now == Some((phases::HOLDING, 2)) && time - since >= 0.5 => Some(Told::To(Action::Land)),
                8 if now == Some((phases::LANDED, -1)) && time - since >= 0.5 => Some(Told::To(Action::Fly)),
                9 if now == Some((phases::HOLDING, 2)) => break,
                _ => None,
            };
            match told {
                Some(Told::Mission) => route.hear(&second, Mission { revision: 2, repeat: false }).unwrap(),
                Some(Told::To(action)) => {
                    settings.action = action;
                    route.set(settings).unwrap();
                }
                None => continue,
            }
            speeds.push(speed);
            (stage, last) = (stage + 1, time);
        }
        assert_eq!(stage, 9, "{profile:?} told only {stage} things");
        // Each of the first six came while it was moving.
        assert!(speeds[..6].iter().all(|speed| *speed > 0.05), "{profile:?}: {speeds:?}");
        continuous(&log);
    }
}

#[test]
fn a_moving_start_is_sent_as_the_vehicle_moves_and_then_never_jumps() {
    // Moving up and away and facing 0.4 rad, it is first sent where it is, as fast as it goes.
    let half = 0.2f64;
    let moving = Motion {
        position: [1.0, -2.0, -6.0],
        velocity: [1.5, -1.0, -0.5],
        attitude: [0.0, 0.0, half.sin(), half.cos()],
        ..Motion::ORIGIN
    };
    for profile in PROFILES {
        let mut route = Route::new(RouteSettings { profile, limits: LIMITS, ..RouteSettings::default() }).unwrap();
        route.hear(&[waypoint([-3.0, 3.0, -4.0], -2.0, 0.0, false)], Mission { revision: 0, repeat: false }).unwrap();
        let mut log = Vec::new();
        for step in 0..=20_000 {
            let time = f64::from(step) / 1000.0;
            let (trajectory, _) = route.step(&Motion { time, ..moving }).unwrap().unwrap();
            log.push((time, trajectory));
        }
        let start = log[0].1;
        assert_eq!((start.position, start.velocity), (moving.position, moving.velocity), "{profile:?}");
        assert!((start.yaw - 0.4).abs() < 1e-12, "{profile:?}: {}", start.yaw);
        continuous(&log);
        assert_eq!(log.last().unwrap().1.position, [-3.0, 3.0, -4.0], "{profile:?}");
    }
}
