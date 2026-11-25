//! What each follower and each controller does with what it is told, a step at a time: an end is
//! said, and a failure is a silence. A command that is not valid lets a controller go at once; a
//! trajectory that has landed lets a follower go once it sees for itself that the ground carries
//! the vehicle, and until then is followed as any other; what stops coming without one is held, and
//! that is said once; what comes again is followed again; before the first, and after time goes
//! back, nothing is sent.
//!
//! Each flies a vehicle whose numbers are easy: 2 kg under 10 m/s² of gravity, so 20 N of weight.
//! Every loop is inert until a test gives it a gain, and nothing here integrates, so every number
//! is a gain times an error. Estimates are a sixteenth of a second apart, from 1 s, and what is
//! told is followed for half a second from the first estimate after it: the estimates at 1 s and
//! after start the loops and are not answered, those to 1.5 s follow it, and from 1.5625 s it is
//! held. A follower sees the ground carry the vehicle once, for half a second running, it has asked
//! no more than 0.9 g and the vehicle has been slower than 0.1 m/s.
use glam::{DQuat, DVec3};
use triq_algorithm_controllers::{
    Cascade, CascadeSettings, FlatnessFollower, FlatnessSettings, Follower, FollowerSettings, Following, PidGains,
    QuaternionController, QuaternionSettings,
};
use triq_message_types::{AttitudeCommand, AttitudeReference, ControlCommand, Motion, Trajectory, modes};

const OFF: PidGains = PidGains { kp: 0.0, ki: 0.0, kd: 0.0, tau: 0.05, min: None, max: None };

/// The time of the `n`-th estimate.
fn at(n: u32) -> f64 {
    1.0 + f64::from(n) / 16.0
}

fn near(actual: &[f64], expected: &[f64]) {
    let off = actual.iter().zip(expected).map(|(a, e)| (a - e).abs()).fold(0.0, f64::max);
    assert!(off < 1e-12, "{actual:?}, not {expected:?}");
}

/// Half a metre south of where it is told to be, still, level and facing north.
fn south(time: f64) -> Motion {
    Motion { time, position: [1.5, 0.0, -3.0], ..Motion::ORIGIN }
}

/// Going north at 1 m/s past 2 m north, 3 m up, facing 0.3 rad and turning right at 0.2 rad/s.
fn going() -> Trajectory {
    Trajectory {
        position: [2.0, 0.0, -3.0],
        velocity: [1.0, 0.0, 0.0],
        yaw: 0.3,
        yaw_rate: 0.2,
        ..Trajectory::default()
    }
}

/// The north loop 1 m/s² per m, damped 1 m/s² per m/s of the velocity error; the down loop 1 m/s²
/// per m; the heading loop 1 rad/s per rad.
fn follower() -> Follower {
    let north = PidGains { kp: 1.0, kd: 1.0, ..OFF };
    let settings = FollowerSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [north, OFF, PidGains { kp: 1.0, ..OFF }],
        yaw: PidGains { kp: 1.0, ..OFF },
        descent_window: 3.0,
        min_lift: 0.4,
        induced_drag: 0.0,
        timeout: 0.5,
        grounded_lift: 0.9,
        settle_speed: 0.1,
        settle_seconds: 0.5,
    };
    Follower::new(settings).unwrap()
}

/// Roll, pitch, yaw rate and thrust, asked for `north` m/s² and a heading that turns at `turning`
/// rad/s: a force per unit of mass of (north, 0, -10), pitched forward by atan(north/10), and the
/// turn about the pitched body's own down, `turning`·cos θ; the weight, level.
fn asked(north: f64, turning: f64) -> [f64; 4] {
    let pitch = (-north).atan2(10.0);
    [0.0, pitch, turning * pitch.cos(), 20.0]
}

/// Following `going()` from `south`: 0.5 m short and 1 m/s slow, 1.5 m/s² north; and the heading
/// 0.3 rad off, 1·0.3 rad/s, with the trajectory's 0.2 rad/s.
fn following_going() -> [f64; 4] {
    asked(1.5, 0.5)
}

/// Holding `going()` at rest, from `south`: 0.5 m short and nothing more, 0.5 m/s² north; and the
/// heading 0.3 rad off, with nothing of the trajectory's turn.
fn holding_going() -> [f64; 4] {
    asked(0.5, 0.3)
}

#[test]
fn a_follower_follows_its_trajectory_until_it_is_stale_then_holds_its_place_and_yaw_at_rest() {
    let mut following = Following::new(follower(), 0.5);
    following.hear(going());
    assert_eq!(following.answer(&south(at(0))), Ok(None));
    for n in 1..=8 {
        let command = following.answer(&south(at(n))).unwrap().expect("it answers");
        assert_eq!((command.time, command.mode, command.valid), (at(n), modes::ATTITUDE_YAW_RATE_THRUST, true));
        near(&command.values, &following_going());
        assert_eq!(following.take_news(), None, "at {}", at(n));
    }
    // Past half a second it holds, for as long as estimates come, and says so once.
    for n in 9..=200 {
        let command = following.answer(&south(at(n))).unwrap().expect("it holds");
        assert_eq!((command.time, command.valid), (at(n), true));
        near(&command.values, &holding_going());
        let news = following.take_news();
        if n == 9 {
            let news = news.expect("it says it holds");
            assert!(news.contains("trajectory stopped coming") && news.contains("holds"), "{news}");
        } else {
            assert_eq!(news, None, "at {}", at(n));
        }
    }
    // A trajectory that comes again is followed again, for its half second, and nothing more is said.
    following.hear(going());
    for n in 201..=208 {
        near(&following.answer(&south(at(n))).unwrap().expect("it answers").values, &following_going());
        assert_eq!(following.take_news(), None);
    }
}

/// Resting on the ground at the origin, still and level, facing north.
fn resting(time: f64) -> Motion {
    Motion { time, ..Motion::ORIGIN }
}

/// At rest 2 m below the origin, facing north, as where a landing ends is, under the ground: the
/// down loop asks a vehicle resting at the origin for 2 m/s² down, a force per kilogram of
/// (0, 0, −8), 16 N, 0.8 g.
fn under_the_ground(landed: bool) -> Trajectory {
    Trajectory { position: [0.0, 0.0, 2.0], landed, ..Trajectory::default() }
}

/// Level, facing north, with 16 N.
const PRESSING: [f64; 4] = [0.0, 0.0, 0.0, 16.0];

#[test]
fn told_it_has_landed_a_follower_follows_until_it_sees_for_itself_that_the_ground_carries_the_vehicle() {
    // Pressing the vehicle onto the ground from the 1st estimate, it asks 0.8 g of a still vehicle:
    // it sees the ground carry it from then, whatever its trajectory says, and its half second has
    // run at the 9th. Told from the 5th that it has landed, a quarter second in, it follows that as
    // any trajectory and lets go from the 10th; told from the 20th, it lets go at once. Then every
    // estimate is answered with a command that is not valid, with the estimate's time: told so with
    // each, to the 200th; told nothing more, to the 300th, long past the timeout; and across the
    // world starting again. A trajectory that does not say it has landed is followed again. None of
    // it is news.
    for (told, let_go) in [(5, 10), (20, 20)] {
        let mut following = Following::new(follower(), 0.5);
        for n in 0..=300 {
            if n <= 200 {
                following.hear(under_the_ground(n >= told));
            }
            let answer = following.answer(&resting(at(n))).unwrap();
            assert_eq!(following.take_news(), None, "at {}", at(n));
            if n == 0 {
                assert_eq!(answer, None);
            } else if n < let_go {
                let command = answer.expect("it follows");
                assert_eq!((command.time, command.valid), (at(n), true), "told at {told}");
                near(&command.values, &PRESSING);
            } else {
                let goodbye = answer.expect("it says goodbye");
                assert_eq!((goodbye.time, goodbye.valid), (at(n), false), "told at {told}");
            }
        }
        for n in 0..=16 {
            let time = f64::from(n) / 16.0;
            let goodbye = following.answer(&resting(time)).unwrap().expect("it says goodbye");
            assert_eq!((goodbye.time, goodbye.valid), (time, false));
        }
        following.hear(under_the_ground(false));
        let again = following.answer(&resting(1.0625)).unwrap().expect("it follows");
        assert!(again.valid, "{again:?}");
        near(&again.values, &PRESSING);
    }
}

#[test]
fn told_it_has_landed_in_the_air_a_follower_brings_the_vehicle_down_and_lets_go_only_once_it_rests() {
    // Its trajectory says it has landed, at rest 2 m under the ground, while the vehicle is 3 m up:
    // the down loop is asked to go no more than its 3 m window below the vehicle, so it asks 0.7 g,
    // and later 0.8, and the vehicle comes down, at 1 m/s here, faster than 0.1 m/s: nothing it sees
    // is the ground, and it follows, asking less than the weight, all the way down. Resting on the
    // ground from the 48th estimate, it asks 0.8 g of a still vehicle; its half second runs to the
    // 56th, and it lets go from the 57th.
    let mut following = Following::new(follower(), 0.5);
    for n in 0..=100 {
        let time = at(n);
        let motion = if n < 48 {
            let fallen = f64::from(n) / 16.0;
            Motion { time, position: [0.0, 0.0, fallen - 3.0], velocity: [0.0, 0.0, 1.0], ..Motion::ORIGIN }
        } else {
            resting(time)
        };
        following.hear(under_the_ground(true));
        let answer = following.answer(&motion).unwrap();
        match n {
            0 => assert_eq!(answer, None),
            1..=56 => {
                let command = answer.expect("it follows");
                assert!(command.valid && command.values[3] < 20.0 - 1e-9, "at {time}: {command:?}");
            }
            _ => assert!(answer.is_some_and(|goodbye| !goodbye.valid), "at {time}"),
        }
    }
    // Pressed onto the ground with 0.95 g, more than its grounded_lift, it never sees the ground,
    // however still the vehicle: half a metre down asks 0.5 m/s².
    let mut following = Following::new(follower(), 0.5);
    let lightly = Trajectory { position: [0.0, 0.0, 0.5], landed: true, ..Trajectory::default() };
    for n in 0..=100 {
        following.hear(lightly);
        let answer = following.answer(&resting(at(n))).unwrap();
        assert!(n == 0 || answer.is_some_and(|command| command.valid && command.values[3] == 19.0), "at {}", at(n));
    }
}

#[test]
fn a_landed_trajectory_that_stops_coming_is_held_and_the_follower_still_lets_go_once_it_sees_the_ground() {
    // Told once that it has landed, 2 m under the ground, with the vehicle 1 m up and coming down at
    // 1 m/s, and then nothing more, as from a path manager stopped just after it said so. Past half a
    // second, from the 9th estimate, it holds that trajectory, which is at rest already, and says
    // so once. The vehicle rests on the ground from the 16th, and the follower lets go from the 25th.
    let mut following = Following::new(follower(), 0.5);
    following.hear(under_the_ground(true));
    for n in 0..=100 {
        let time = at(n);
        let motion = if n < 16 {
            let fallen = f64::from(n) / 16.0;
            Motion { time, position: [0.0, 0.0, fallen - 1.0], velocity: [0.0, 0.0, 1.0], ..Motion::ORIGIN }
        } else {
            resting(time)
        };
        let answer = following.answer(&motion).unwrap();
        let news = following.take_news();
        assert_eq!(news.is_some(), n == 9, "at {time}: {news:?}");
        match n {
            0 => assert_eq!(answer, None),
            1..=24 => assert!(answer.is_some_and(|command| command.valid), "at {time}"),
            _ => assert!(answer.is_some_and(|goodbye| !goodbye.valid), "at {time}"),
        }
    }
}

#[test]
fn a_follower_sends_nothing_before_its_first_trajectory_nor_after_time_goes_back() {
    let mut following = Following::new(follower(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&south(at(n))), Ok(None));
    }
    following.hear(going());
    near(&following.answer(&south(at(11))).unwrap().expect("it answers").values, &following_going());
    // The world starts again at 0: what it was told came before, and is neither followed nor held,
    // though the new clock runs on past when it came.
    for n in 0..=60 {
        assert_eq!(following.answer(&south(f64::from(n) / 16.0)), Ok(None), "at {} s", f64::from(n) / 16.0);
    }
    assert_eq!(following.take_news(), None);
}

#[test]
fn with_a_timeout_of_0_a_follower_follows_its_trajectory_until_a_newer_one_comes() {
    let mut following = Following::new(follower(), 0.0);
    following.hear(going());
    following.answer(&south(at(0))).unwrap();
    for n in 1..=400 {
        near(&following.answer(&south(at(n))).unwrap().expect("it answers").values, &following_going());
    }
    assert_eq!(following.take_news(), None);
    // And through the world starting again, as before.
    assert_eq!(following.answer(&south(0.0)), Ok(None));
    near(&following.answer(&south(0.0625)).unwrap().expect("it answers").values, &following_going());
}

#[test]
fn let_go_once_and_flown_again_a_follower_sees_the_ground_for_itself_again_before_it_lets_go() {
    // It lands, and lets go. Told to fly, it follows again, 3 m up and moving. Told there that it
    // has landed, while it is in the air, it does not let go because it did before: it follows
    // the landing down, and lets go only once it rests and has seen the ground for half a second
    // more. What it saw of the ground on its first landing is not what it sees now.
    let mut following = Following::new(follower(), 0.5);
    for n in 0..=20 {
        following.hear(under_the_ground(true));
        following.answer(&resting(at(n))).unwrap();
    }
    let goodbye = following.answer(&resting(at(21))).unwrap().expect("it has let go");
    assert!(!goodbye.valid);
    let aloft =
        |n: u32| Motion { time: at(n), position: [0.0, 0.0, -3.0], velocity: [0.0, 0.0, 1.0], ..Motion::ORIGIN };
    for n in 22..=30 {
        following.hear(Trajectory { position: [0.0, 0.0, -3.0], ..Trajectory::default() });
        assert!(following.answer(&aloft(n)).unwrap().is_some_and(|command| command.valid), "it flies again");
    }
    for n in 31..=40 {
        following.hear(under_the_ground(true));
        let command = following.answer(&aloft(n)).unwrap().expect("it answers");
        assert!(command.valid, "at {} it let go in the air, as it had once on the ground", at(n));
    }
    // Resting from the 41st estimate, its half second runs to the 49th: it lets go from the 50th.
    for n in 41..=55 {
        following.hear(under_the_ground(true));
        let answer = following.answer(&resting(at(n))).unwrap().expect("it answers");
        assert_eq!(answer.valid, n < 50, "at the {n}th estimate");
    }
}

/// The flatness follower of the same vehicle, flown as told, with the same north and down loops.
fn flatness() -> FlatnessFollower {
    let north = PidGains { kp: 1.0, kd: 1.0, ..OFF };
    let settings = FlatnessSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [north, OFF, PidGains { kp: 1.0, ..OFF }],
        descent_window: 3.0,
        min_lift: 0.4,
        max_tilt: None,
        induced_drag: 0.0,
        timeout: 0.5,
        grounded_lift: 0.9,
        settle_speed: 0.1,
        settle_seconds: 0.5,
    };
    FlatnessFollower::new(settings).unwrap()
}

/// Its reference's rates, its thrust, and the down axis it aims for.
fn flown(command: &AttitudeCommand) -> ([f64; 3], f64, DVec3) {
    (command.reference.rates, command.thrust, DQuat::from_array(command.attitude) * DVec3::Z)
}

#[test]
fn a_flatness_follower_follows_its_trajectory_until_it_is_stale_then_holds_its_place_and_yaw_at_rest() {
    // Following, the reference is level, facing 0.3 rad and turning at the trajectory's 0.2 rad/s
    // about down; what it aims at makes the force (1.5, 0, -10) per kilogram, 2·√102.25 N along its
    // own down axis. Held, the reference turns at nothing, and the force is (0.5, 0, -10).
    let mut following = Following::new(flatness(), 0.5);
    following.hear(going());
    assert_eq!(following.answer(&south(at(0))), Ok(None));
    let along = |north: f64| DVec3::new(-north, 0.0, 10.0).normalize();
    for n in 1..=8 {
        let command = following.answer(&south(at(n))).unwrap().expect("it answers");
        let (rates, thrust, down) = flown(&command);
        near(&rates, &[0.0, 0.0, 0.2]);
        near(&[thrust, command.reference.thrust], &[2.0 * 102.25f64.sqrt(), 20.0]);
        assert!((down - along(1.5)).length() < 1e-12, "{down}");
        assert_eq!((command.time, command.valid), (at(n), true));
    }
    for n in 9..=200 {
        let command = following.answer(&south(at(n))).unwrap().expect("it holds");
        let (rates, thrust, down) = flown(&command);
        near(&rates, &[0.0; 3]);
        near(&[thrust, command.reference.thrust], &[2.0 * 100.25f64.sqrt(), 20.0]);
        assert!((down - along(0.5)).length() < 1e-12, "{down}");
        let news = following.take_news();
        assert_eq!(news.is_some(), n == 9, "at {}: {news:?}", at(n));
    }
    following.hear(going());
    assert_eq!(flown(&following.answer(&south(at(201))).unwrap().expect("it answers")).0, [0.0, 0.0, 0.2]);
    assert_eq!(following.take_news(), None);
}

#[test]
fn told_it_has_landed_a_flatness_follower_follows_until_it_sees_for_itself_that_the_ground_carries_the_vehicle() {
    // As the trajectory follower: pressing from the 1st estimate, its reference the trajectory's
    // own, level with the weight, and what it aims at level with 2·8 N; told from the 5th that it
    // has landed, it lets go from the 10th, and says so for every estimate after.
    let mut following = Following::new(flatness(), 0.5);
    for n in 0..=100 {
        following.hear(under_the_ground(n >= 5));
        let answer = following.answer(&resting(at(n))).unwrap();
        match n {
            0 => assert_eq!(answer, None),
            1..=9 => {
                let command = answer.expect("it follows");
                assert!(command.valid);
                near(&command.attitude, &Motion::ORIGIN.attitude);
                near(&command.reference.attitude, &Motion::ORIGIN.attitude);
                near(&[command.thrust, command.reference.thrust], &[16.0, 20.0]);
            }
            _ => assert!(answer.is_some_and(|goodbye| goodbye.time == at(n) && !goodbye.valid), "at {}", at(n)),
        }
    }
    assert_eq!(following.take_news(), None);
    // Pressing a still vehicle with 0.95 g, more than its grounded_lift, it never sees the ground:
    // half a metre down asks 0.5 m/s², a thrust of 19 N.
    let mut following = Following::new(flatness(), 0.5);
    let lightly = Trajectory { position: [0.0, 0.0, 0.5], landed: true, ..Trajectory::default() };
    for n in 0..=100 {
        following.hear(lightly);
        let answer = following.answer(&resting(at(n))).unwrap();
        assert!(n == 0 || answer.is_some_and(|command| command.valid && command.thrust == 19.0), "at {}", at(n));
    }
}

#[test]
fn a_flatness_follower_sends_nothing_before_its_first_trajectory_nor_after_time_goes_back() {
    let mut following = Following::new(flatness(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&south(at(n))), Ok(None));
    }
    following.hear(going());
    assert!(following.answer(&south(at(11))).unwrap().is_some());
    for n in 0..=60 {
        assert_eq!(following.answer(&south(f64::from(n) / 16.0)), Ok(None));
    }
    assert_eq!(following.take_news(), None);
}

/// The cascade of the same vehicle, which hovers at half throttle, with every loop inert.
fn cascade_settings() -> CascadeSettings {
    CascadeSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [OFF; 3],
        velocity: [OFF; 3],
        attitude: [OFF; 3],
        rates: [OFF; 3],
        yaw: OFF,
        max_angle: [1.2; 2],
        max_rate: [5.0; 3],
        max_torque: [100.0; 3],
        min_throttle: 0.0,
        max_throttle: 1.0,
        equilibrium_throttle: 0.5,
        timeout: 0.5,
    }
}

/// Roll and pitch held at 1 N m per radian, and the yaw rate at 1 N m per rad/s; the velocity north
/// at 0.1 g per m/s, and down at 0.4.
fn cascade() -> Cascade {
    let one = PidGains { kp: 1.0, ..OFF };
    let velocity = [PidGains { kp: 0.1, ..OFF }, OFF, PidGains { kp: 0.4, ..OFF }];
    let settings =
        CascadeSettings { velocity, attitude: [one, one, OFF], rates: [OFF, OFF, one], ..cascade_settings() };
    Cascade::new(settings).unwrap()
}

/// Rolled 0.1 rad and pitched 0.05, facing north, going north at 2 m/s and sinking at 0.5, and
/// turning right about its own down at 0.3 rad/s.
fn tilted(time: f64) -> Motion {
    let attitude = DQuat::from_rotation_y(0.05) * DQuat::from_rotation_x(0.1);
    Motion { time, velocity: [2.0, 0.0, 0.5], attitude: attitude.to_array(), rates: [0.0, 0.0, 0.3], ..Motion::ORIGIN }
}

/// Roll 0.1, pitch 0.2, turning about down at 0.5 rad/s, with 25 N.
fn turning() -> ControlCommand {
    ControlCommand { time: 0.0, mode: modes::ATTITUDE_YAW_RATE_THRUST, values: [0.1, 0.2, 0.5, 25.0], valid: true }
}

fn wrench_of(command: [f64; 4]) -> ControlCommand {
    ControlCommand { time: 0.0, mode: modes::WRENCH, values: command, valid: true }
}

#[test]
fn a_cascade_follows_its_command_until_it_is_stale_then_holds_a_velocity_of_nothing() {
    // Asked for a roll, a pitch and a turn, it holds them: 1 N m per radian of what is off, and 1
    // N m per rad/s. Held, it is asked for no velocity and no yaw rate, `VELOCITY_YAW_RATE` with
    // nothing: going 2 m/s north and sinking at 0.5, that is 0.2 g back and 0.2 g up, a force per
    // unit of weight along (0.2, 0, 1.2), so no roll, a pitch of atan2(0.2, 1.2) nose up, and 1.2
    // weights made at the tilt it has, 24 N over cos 0.1 cos 0.05; and against its turn, -0.3 N m,
    // not the 0.5 rad/s it was turning at before.
    let mut following = Following::new(cascade(), 0.5);
    following.hear(turning());
    assert_eq!(following.answer(&tilted(at(0))), Ok(None));
    for n in 1..=8 {
        let wrench = following.answer(&tilted(at(n))).unwrap().expect("it answers");
        assert_eq!((wrench.time, wrench.force), (at(n), [0.0, 0.0, -25.0]));
        near(&wrench.torque, &[0.0, 0.15, 0.2]);
    }
    assert_eq!(following.take_news(), None);
    let thrust = 24.0 / (0.1f64.cos() * 0.05f64.cos());
    for n in 9..=200 {
        let wrench = following.answer(&tilted(at(n))).unwrap().expect("it holds");
        assert_eq!(wrench.time, at(n));
        near(&wrench.force, &[0.0, 0.0, -thrust]);
        near(&wrench.torque, &[-0.1, 0.2f64.atan2(1.2) - 0.05, -0.3]);
        let news = following.take_news();
        if n == 9 {
            let news = news.expect("it says it holds");
            assert!(news.contains("command stopped coming") && news.contains("still"), "{news}");
        } else {
            assert_eq!(news, None, "at {}", at(n));
        }
    }
    following.hear(turning());
    near(&following.answer(&tilted(at(201))).unwrap().expect("it answers").torque, &[0.0, 0.15, 0.2]);
    assert_eq!(following.take_news(), None);
}

#[test]
fn a_command_that_is_not_valid_lets_a_cascade_go_at_once_and_it_sends_nothing() {
    // Its roll rate loop only integrates, 1 N m per rad/s each second, so that the torque says what
    // the loop learned: a command after the goodbye starts it from nothing.
    let learning = PidGains { ki: 1.0, ..OFF };
    let settings = CascadeSettings { rates: [learning, OFF, OFF], ..cascade_settings() };
    let mut following = Following::new(Cascade::new(settings).unwrap(), 0.5);
    let roll = ControlCommand { time: 0.0, mode: modes::BODY_RATES_THRUST, values: [1.0, 0.0, 0.0, 20.0], valid: true };
    following.hear(roll);
    following.answer(&Motion { time: at(0), ..Motion::ORIGIN }).unwrap();
    for n in 1..=4 {
        let wrench = following.answer(&Motion { time: at(n), ..Motion::ORIGIN }).unwrap().expect("it answers");
        assert_eq!(wrench.torque[0], f64::from(n - 1) / 16.0);
    }
    following.hear(ControlCommand { valid: false, ..roll });
    for n in 5..=40 {
        assert_eq!(following.answer(&Motion { time: at(n), ..Motion::ORIGIN }), Ok(None), "at {}", at(n));
    }
    assert_eq!(following.take_news(), None);
    following.hear(roll);
    let again = following.answer(&Motion { time: at(41), ..Motion::ORIGIN }).unwrap().expect("it answers");
    assert_eq!(again.torque, [0.0; 3]);
}

#[test]
fn an_estimate_less_than_a_second_older_than_the_last_is_passed_over_and_one_a_second_older_is_another_world() {
    // As the path manager does. Its roll rate loop only integrates, 1 N m per rad/s each second, so
    // that the torque says what time it has stepped across: (n − 1)/16 at the n-th estimate. One
    // half a second older than the 4th, or 0.999 s, is passed over: nothing is sent and nothing
    // changes, and the 5th is answered as if it had never come, 4/16. One a second older than the
    // 5th is of another world, which started again: what the cascade was told is let go of, and
    // nothing is sent until a new command comes, which its loops follow from nothing.
    let learning = PidGains { ki: 1.0, ..OFF };
    let settings = CascadeSettings { rates: [learning, OFF, OFF], ..cascade_settings() };
    let mut following = Following::new(Cascade::new(settings).unwrap(), 0.5);
    let roll = ControlCommand { time: 0.0, mode: modes::BODY_RATES_THRUST, values: [1.0, 0.0, 0.0, 20.0], valid: true };
    let level = |time: f64| Motion { time, ..Motion::ORIGIN };
    following.hear(roll);
    following.answer(&level(at(0))).unwrap();
    for n in 1..=4 {
        following.answer(&level(at(n))).unwrap();
    }
    for back in [0.5, 0.999] {
        assert_eq!(following.answer(&level(at(4) - back)), Ok(None), "{back} s back");
    }
    assert_eq!(following.answer(&level(at(5))).unwrap().expect("it answers").torque, [4.0 / 16.0, 0.0, 0.0]);
    for n in 0..=4 {
        assert_eq!(following.answer(&level(at(5) - 1.0 + f64::from(n) / 16.0)), Ok(None));
    }
    following.hear(roll);
    let again = following.answer(&level(at(5) - 1.0 + 5.0 / 16.0)).unwrap().expect("it answers");
    assert_eq!(again.torque, [0.0; 3]);
}

#[test]
fn a_step_the_arithmetic_refuses_changes_nothing_and_the_next_is_stepped_from_the_last_it_took() {
    // Estimates 0.04 s apart, the roll rate loop only integrating 1 N m per rad/s each second: the
    // 2nd answers 0.04 N m. The 3rd has a position that is not a number, and the cascade refuses
    // it; the 4th is stepped across the 0.08 s from the 2nd, and answers 0.12 N m.
    let learning = PidGains { ki: 1.0, ..OFF };
    let settings = CascadeSettings { rates: [learning, OFF, OFF], ..cascade_settings() };
    let mut following = Following::new(Cascade::new(settings).unwrap(), 0.5);
    following.hear(ControlCommand {
        time: 0.0,
        mode: modes::BODY_RATES_THRUST,
        values: [1.0, 0.0, 0.0, 20.0],
        valid: true,
    });
    let level = |n: u32| Motion { time: 1.0 + 0.04 * f64::from(n), ..Motion::ORIGIN };
    following.answer(&level(0)).unwrap();
    following.answer(&level(1)).unwrap();
    near(&following.answer(&level(2)).unwrap().expect("it answers").torque, &[0.04, 0.0, 0.0]);
    assert!(following.answer(&Motion { position: [f64::NAN, 0.0, 0.0], ..level(3) }).is_err());
    near(&following.answer(&level(4)).unwrap().expect("it answers").torque, &[0.12, 0.0, 0.0]);
}

#[test]
fn a_cascade_sends_nothing_before_its_first_command_nor_after_time_goes_back() {
    let mut following = Following::new(cascade(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&tilted(at(n))), Ok(None));
    }
    following.hear(wrench_of([0.1, 0.2, 0.3, 25.0]));
    assert!(following.answer(&tilted(at(11))).unwrap().is_some());
    for n in 0..=60 {
        assert_eq!(following.answer(&tilted(f64::from(n) / 16.0)), Ok(None));
    }
    assert_eq!(following.take_news(), None);
}

/// The quaternion controller of the same vehicle: 1 N m per unit of error about each axis, and
/// about down damped by 1 N m per rad/s.
fn quaternion() -> QuaternionController {
    let one = PidGains { kp: 1.0, ..OFF };
    let settings = QuaternionSettings {
        mass: 2.0,
        gravity: 10.0,
        inertia: [[0.1, 0.0, 0.0], [0.0, 0.2, 0.0], [0.0, 0.0, 0.3]],
        attitude: [one, one, PidGains { kd: 1.0, ..one }],
        max_torque: [100.0; 3],
        min_thrust: 0.0,
        max_thrust: 100.0,
        max_tilt: None,
        vertical_damping: 1.0,
        timeout: 0.5,
    };
    QuaternionController::new(settings).unwrap()
}

/// Facing 1 rad, rolled 0.2 rad, sinking at 0.5 m/s, and turning about its own down at 0.3 rad/s.
fn banked(time: f64) -> Motion {
    let attitude = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_x(0.2);
    Motion { time, velocity: [0.0, 0.0, 0.5], attitude: attitude.to_array(), rates: [0.0, 0.0, 0.3], ..Motion::ORIGIN }
}

/// To be as `banked` is, turning as it turns, with 25 N.
fn as_it_is() -> AttitudeCommand {
    let attitude = (DQuat::from_rotation_z(1.0) * DQuat::from_rotation_x(0.2)).to_array();
    let reference =
        AttitudeReference { attitude, rates: [0.0, 0.0, 0.3], angular_acceleration: [0.0; 3], thrust: 25.0 };
    AttitudeCommand { time: 0.0, reference, attitude, thrust: 25.0, valid: true }
}

#[test]
fn a_quaternion_controller_follows_its_command_until_it_is_stale_then_holds_the_vehicle_level_facing_as_it_does() {
    // Asked to be as it is, it needs no torque: nothing is off, and ω × Jω is none for a turn about
    // a principal axis. Held, it aims level, facing 1 rad as it does, with the weight and what
    // stops its sinking: the tilt to take off is 0.2 rad about its front, an error of 2 sin 0.1,
    // turned back at 1 N m per unit; about down nothing is off, and the turn is damped, -0.3 N m.
    // Sinking at 0.5 m/s, with 1 per second of damping, it asks for 2·(10 + 0.5) = 21 N along the
    // world's up, made along the body's, 21 cos 0.2.
    let mut following = Following::new(quaternion(), 0.5);
    following.hear(as_it_is());
    assert_eq!(following.answer(&banked(at(0))), Ok(None));
    for n in 1..=8 {
        let wrench = following.answer(&banked(at(n))).unwrap().expect("it answers");
        assert_eq!(wrench.time, at(n));
        near(&wrench.force, &[0.0, 0.0, -25.0]);
        near(&wrench.torque, &[0.0; 3]);
    }
    assert_eq!(following.take_news(), None);
    for n in 9..=200 {
        let wrench = following.answer(&banked(at(n))).unwrap().expect("it holds");
        assert_eq!(wrench.time, at(n));
        near(&wrench.force, &[0.0, 0.0, -21.0 * 0.2f64.cos()]);
        near(&wrench.torque, &[-2.0 * 0.1f64.sin(), 0.0, -0.3]);
        let news = following.take_news();
        if n == 9 {
            let news = news.expect("it says it holds");
            assert!(news.contains("attitude stopped coming") && news.contains("level"), "{news}");
        } else {
            assert_eq!(news, None, "at {}", at(n));
        }
    }
    following.hear(as_it_is());
    near(&following.answer(&banked(at(201))).unwrap().expect("it answers").force, &[0.0, 0.0, -25.0]);
    assert_eq!(following.take_news(), None);
}

#[test]
fn a_quaternion_controllers_hold_stops_a_rise_or_a_fall_within_its_thrust_limits() {
    // Level and held, it asks for the weight and k·v_down more per kilogram, k = 1/s: sinking at
    // 0.5 m/s, 2·(10 + 0.5) N; rising at 0.5, 2·(10 − 0.5). Rising at 20 m/s it would ask for less
    // than nothing, and gets the least, none here; falling at 50, for 120 N, and gets the most, 100.
    for (sinking, thrust) in [(0.5, 21.0), (-0.5, 19.0), (-20.0, 0.0), (50.0, 100.0)] {
        let mut following = Following::new(quaternion(), 1.0 / 16.0);
        following.hear(as_it_is());
        let level = |n: u32| Motion { time: at(n), velocity: [0.0, 0.0, sinking], ..Motion::ORIGIN };
        following.answer(&level(0)).unwrap();
        following.answer(&level(1)).unwrap();
        let held = following.answer(&level(2)).unwrap().expect("it holds");
        near(&held.force, &[0.0, 0.0, -thrust]);
        assert!(following.take_news().is_some(), "sinking at {sinking} m/s");
    }
}

#[test]
fn a_command_that_is_not_valid_lets_a_quaternion_controller_go_at_once_and_it_sends_nothing() {
    let mut following = Following::new(quaternion(), 0.5);
    following.hear(as_it_is());
    for n in 0..=3 {
        following.answer(&banked(at(n))).unwrap();
    }
    following.hear(AttitudeCommand { valid: false, ..as_it_is() });
    for n in 4..=40 {
        assert_eq!(following.answer(&banked(at(n))), Ok(None), "at {}", at(n));
    }
    assert_eq!(following.take_news(), None);
    following.hear(as_it_is());
    assert!(following.answer(&banked(at(41))).unwrap().is_some());
}

#[test]
fn a_quaternion_controller_sends_nothing_before_its_first_command_nor_after_time_goes_back() {
    let mut following = Following::new(quaternion(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&banked(at(n))), Ok(None));
    }
    following.hear(as_it_is());
    assert!(following.answer(&banked(at(11))).unwrap().is_some());
    for n in 0..=60 {
        assert_eq!(following.answer(&banked(f64::from(n) / 16.0)), Ok(None));
    }
    assert_eq!(following.take_news(), None);
}

#[test]
fn new_settings_keep_what_is_followed_and_whether_it_is_held() {
    // Held, and given new settings: it goes on holding, and says nothing more.
    let mut following = Following::new(follower(), 0.5);
    following.hear(going());
    for n in 0..=9 {
        following.answer(&south(at(n))).unwrap();
    }
    assert!(following.take_news().is_some());
    following.set(follower(), 0.5);
    near(&following.answer(&south(at(10))).unwrap().expect("it holds").values, &holding_going());
    assert_eq!(following.take_news(), None);
}

#[test]
fn a_trajectory_that_stops_again_after_it_came_back_is_said_again() {
    // Held from the 9th estimate and said once; followed again from the 20th; stale again half a
    // second after that, from the 29th: a second failure, said again.
    let mut following = Following::new(follower(), 0.5);
    following.hear(going());
    let mut said = Vec::new();
    for n in 0..=40 {
        if n == 20 {
            following.hear(going());
        }
        following.answer(&south(at(n))).unwrap();
        if following.take_news().is_some() {
            said.push(n);
        }
    }
    assert_eq!(said, [9, 29]);
}

#[test]
fn held_a_trajectory_keeps_nothing_of_how_it_was_changing() {
    // Speeding up and turning faster, its jerk, snap and yaw acceleration all at work: held at rest,
    // the flatness follower's reference is level and turns at nothing, its angular acceleration
    // none, with the weight, 20 N, whatever the trajectory's own were.
    let changing = Trajectory {
        acceleration: [1.0, 0.5, -0.5],
        jerk: [0.5, 0.2, 0.1],
        snap: [0.3, -0.2, 0.1],
        yaw_acceleration: 0.1,
        ..going()
    };
    let mut following = Following::new(flatness(), 0.5);
    following.hear(changing);
    following.answer(&south(at(0))).unwrap();
    let followed = following.answer(&south(at(1))).unwrap().expect("it answers");
    assert!(followed.reference.angular_acceleration.iter().all(|value| value.abs() > 1e-3), "{followed:?}");
    for n in 2..=8 {
        following.answer(&south(at(n))).unwrap();
    }
    let held = following.answer(&south(at(9))).unwrap().expect("it holds");
    near(&held.reference.rates, &[0.0; 3]);
    near(&held.reference.angular_acceleration, &[0.0; 3]);
    near(&[held.reference.thrust], &[20.0]);
}
