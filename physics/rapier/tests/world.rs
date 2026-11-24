//! The world alone: rapier in north, east and down, flown with the models directly. No triq, no
//! sleeping. The world's g is 9.81 m/s², and it steps at 400 Hz here.
use glam::{DMat3, DQuat, DVec3};
use std::sync::mpsc;
use std::time::Duration;
use triq_models::mount::Mount;
use triq_models::{
    Actuation, Blueprint, Freedom, Motion, Shape, Wrench, double_integrator, multirotor, single_integrator, unicycle,
};
use triq_physics_rapier::world::{Handle, Start, World, size};

const DT: f64 = 1.0 / 400.0;
const G: f64 = 9.81;

/// A solid ball of 1 kg and 10 cm radius that gravity pulls and forces move.
fn ball() -> Blueprint {
    Blueprint {
        mass: 1.0,
        inertia: DMat3::from_diagonal(DVec3::splat(0.4 * 0.01)),
        shape: Shape::Ball { radius: 0.1 },
        friction: 0.5,
        freedom: Freedom::Free,
        weightless: false,
    }
}

/// The default multirotor: a box of 3.5 kg, 0.74 by 0.74 by 0.2 m.
fn quad() -> Blueprint {
    multirotor::blueprint(&multirotor::Settings::default()).unwrap()
}

fn at(north: f64, east: f64, down: f64) -> Start {
    Start::level(DVec3::new(north, east, down), 0.0, 0.0)
}

fn motion(world: &World, body: Handle) -> Motion {
    world.motion(body).expect("the body is in the world")
}

fn wrench(force: DVec3, torque: DVec3) -> Actuation {
    Actuation::Wrench(Wrench { force, torque })
}

/// The world's angular momentum of a body that moves as `motion` does, with `inertia`.
fn momentum(motion: &Motion, inertia: DMat3) -> DVec3 {
    motion.attitude * (inertia * motion.rates)
}

/// The angle of the shorter turn from `from` to `to`, in radians, from its sine and cosine:
/// glam's `angle_between` goes through a cosine alone, and sees no turn under 3 · 10⁻⁸ rad.
fn angle(from: DQuat, to: DQuat) -> f64 {
    let turn = from.inverse() * to;
    2.0 * turn.xyz().length().atan2(turn.w.abs())
}

/// The attitude halfway along the turn from `before` to `after`, for a turn of less than half
/// a turn, as a step's is: the middle of the arc between them is the middle of the chord, made
/// a unit.
fn halfway(before: DQuat, after: DQuat) -> DQuat {
    (before + after).normalize()
}

/// How fast rapier turns a body over a step whose turning is `rate`, in rad/s: by 2 atan(rate h / 2)
/// in each of its four substeps of h = DT / 4, which is (rate h)³ / 12 short of rate h.
fn turned_at(rate: f64) -> f64 {
    8.0 * (rate * DT / 8.0).atan() / DT
}

#[test]
fn a_dropped_body_falls_half_g_t_squared_and_feels_nothing() {
    let mut world = World::new(DT);
    let body = world.add(&ball(), at(0.0, 0.0, -100.0));
    for _ in 0..400 {
        world.step();
        let falling = motion(&world, body);
        // In free fall an accelerometer reads nothing.
        assert!(falling.specific_force.length() < 1e-9, "{}", falling.specific_force);
    }
    let fallen = motion(&world, body);
    let t = world.time();
    assert!((fallen.velocity.z - G * t).abs() < 1e-9, "{}", fallen.velocity);
    // Semi-implicit Euler moves each step by the velocity at the step's end, so it falls ahead of
    // ½gt² by ½gt·h for steps of h: no more than ½gt·dt, however a step is divided.
    let ahead = fallen.position.z - (-100.0 + 0.5 * G * t * t);
    assert!((0.0..=0.5 * G * t * DT).contains(&ahead), "{ahead} m ahead of ½gt²");
    assert_eq!((fallen.position.x, fallen.position.y), (0.0, 0.0));
}

#[test]
fn a_box_dropped_onto_the_ground_comes_to_rest_does_not_sink_and_feels_one_g_upward() {
    let mut world = World::new(DT);
    // Resting, its centre is half its height, 0.1 m, above the ground. It starts 5 cm higher.
    let body = world.add(&quad(), at(0.0, 0.0, -0.15));
    for _ in 0..400 {
        world.step();
    }
    for _ in 0..400 {
        world.step();
        let resting = motion(&world, body);
        assert!(resting.velocity.length() < 1e-6, "{}", resting.velocity);
        assert!((resting.position.z + 0.1).abs() < 1e-5, "its centre is at {} m", resting.position.z);
        let error = resting.specific_force - DVec3::new(0.0, 0.0, -G);
        assert!(error.length() < 1e-3, "{}", resting.specific_force);
    }
}

#[test]
fn a_box_resting_on_another_feels_one_g_as_the_one_under_it_does() {
    // rapier's single pass over each contact leaves the upper box many m/s² from one g.
    for rate in [100.0, 400.0] {
        let mut world = World::new(1.0 / rate);
        let under = world.add(&quad(), at(0.0, 0.0, -0.1));
        // A centimetre above where it rests on the other, 0.1 + 0.2 m up.
        let over = world.add(&quad(), at(0.0, 0.0, -0.31));
        let second = rate as usize;
        for _ in 0..second {
            world.step();
        }
        for _ in 0..second {
            world.step();
            for (body, centre) in [(under, -0.1), (over, -0.3)] {
                let resting = motion(&world, body);
                let error = resting.specific_force - DVec3::new(0.0, 0.0, -G);
                assert!(error.length() < 1e-3, "{} at {rate} Hz, {centre} m", resting.specific_force);
                // Landing, the upper one may slide a little on the other.
                assert!((resting.position - DVec3::new(0.0, 0.0, centre)).length() < 1e-3, "{}", resting.position);
            }
        }
    }
}

#[test]
fn a_body_goes_as_fast_as_it_is_pushed_to() {
    // rapier would hold every body to 400 m/s.
    let settings = double_integrator::Settings::default();
    let mut world = World::new(DT);
    let body = world.add(&double_integrator::blueprint(&settings).unwrap(), at(0.0, 0.0, -10.0));
    let told = double_integrator::Command { linear: DVec3::new(100.0, 0.0, 0.0), angular: DVec3::ZERO };
    for _ in 0..2400 {
        world.actuate(body, &double_integrator::drive(&settings, &motion(&world, body), Some(&told)));
        world.step();
    }
    let fast = motion(&world, body);
    assert!((fast.velocity.x - 600.0).abs() < 1e-6, "{} after 6 s at 100 m/s²", fast.velocity);
    assert!((fast.specific_force - DVec3::new(100.0, 0.0, -G)).length() < 1e-6, "{}", fast.specific_force);
}

/// A world with a body of `blueprint` that has rested on the ground for a second, and has just
/// been made again from `remade`.
fn landed_then_remade(blueprint: &Blueprint, remade: &Blueprint) -> (World, Handle) {
    let mut world = World::new(DT);
    let body = world.add(blueprint, at(0.0, 0.0, 0.0));
    for _ in 0..400 {
        world.step();
    }
    world.remake(body, remade);
    (world, body)
}

#[test]
fn a_landed_body_made_taller_rests_on_the_ground_and_feels_one_g() {
    let taller = multirotor::Settings { size: [0.74, 0.74, 0.6], ..Default::default() };
    let (mut world, body) = landed_then_remade(&quad(), &multirotor::blueprint(&taller).unwrap());
    // Half its new height up, at once.
    assert!((motion(&world, body).position.z + 0.3).abs() < 1e-9, "{}", motion(&world, body).position);
    for _ in 0..400 {
        world.step();
        let resting = motion(&world, body);
        assert!((resting.specific_force - DVec3::new(0.0, 0.0, -G)).length() < 1e-3, "{}", resting.specific_force);
        assert!(resting.velocity.length() < 1e-6, "{}", resting.velocity);
    }
}

#[test]
fn a_unicycle_made_taller_rests_on_the_ground() {
    let low = unicycle::blueprint(&unicycle::Settings::default()).unwrap();
    let tall = unicycle::Settings { size: [0.6, 0.4, 0.6], ..Default::default() };
    let (mut world, body) = landed_then_remade(&low, &unicycle::blueprint(&tall).unwrap());
    for _ in 0..10 {
        world.step();
        assert_eq!(motion(&world, body).position, DVec3::new(0.0, 0.0, -0.3));
    }
}

#[test]
fn a_landed_body_made_heavier_feels_one_g_throughout() {
    let heavier = multirotor::Settings { mass: 4.0, ..Default::default() };
    let (mut world, body) = landed_then_remade(&quad(), &multirotor::blueprint(&heavier).unwrap());
    for step in 0..400 {
        world.step();
        let resting = motion(&world, body);
        // rapier starts each contact from the push it took the step before, for the lighter body,
        // and closes on the heavier one's within two steps. Made again from nothing, the contact
        // started from no push at all, and the body felt 0.3 m/s² from one g.
        let bound = if step < 2 { 1e-2 } else { 1e-3 };
        assert!((resting.specific_force - DVec3::new(0.0, 0.0, -G)).length() < bound, "{}", resting.specific_force);
    }
}

#[test]
fn a_box_pushed_along_the_ground_holds_or_slides_by_its_own_friction() {
    // The default multirotor's friction is 0.5: against the ground, a push of more than half its
    // weight slides it, at the push less half its weight over its mass.
    let push = |share: f64| {
        let mut world = World::new(DT);
        let body = world.add(&quad(), at(0.0, 0.0, -0.1));
        for _ in 0..400 {
            world.actuate(body, &wrench(DVec3::new(share * 3.5 * G, 0.0, 0.0), DVec3::ZERO));
            world.step();
        }
        motion(&world, body).velocity
    };
    assert!(push(0.4).length() < 1e-6, "{}", push(0.4));
    let slid = push(0.6);
    assert!((slid - DVec3::new(0.1 * G, 0.0, 0.0)).length() < 1e-3, "{slid} after a second");
}

#[test]
fn a_body_spinning_with_no_torque_keeps_its_angular_momentum() {
    let inertia = DMat3::from_diagonal(DVec3::new(1.0, 2.0, 3.0));
    let tumbler = Blueprint { inertia, weightless: true, ..ball() };
    let mut world = World::new(DT);
    let body = world.add(&tumbler, at(0.0, 0.0, -10.0));
    // One step of torque starts it turning about an axis that is none of its principal axes.
    let rates = DVec3::new(1.0, 0.1, 1.0);
    world.actuate(body, &wrench(DVec3::ZERO, inertia * rates / DT));
    world.step();
    // Its rates are the mean over a step, and over that one it was still spinning up: a step
    // later they are of a step of turning freely.
    world.step();
    let start = momentum(&motion(&world, body), inertia);
    let (mut slowest, mut fastest) = (f64::INFINITY, f64::NEG_INFINITY);
    for _ in 0..4000 {
        world.step();
        let turning = motion(&world, body);
        (slowest, fastest) = (slowest.min(turning.rates.x), fastest.max(turning.rates.x));
        // rapier corrects the turning of the axes by an explicit, first-order step, scaled to keep
        // the size of the momentum. Each step is off by about (|ω| dt)² of it, so over T = 10 s
        // the momentum strays by no more than |ω|² dt T of itself.
        let bound = rates.length_squared() * DT * 10.0 * start.length();
        let strayed = (momentum(&turning, inertia) - start).length();
        assert!(strayed < bound, "{strayed} from {start}");
    }
    // It tumbles: its rates about its own axes change. A body that kept its rates would keep a
    // momentum that turns with it.
    assert!(fastest - slowest > 0.1, "its roll rate stays between {slowest} and {fastest}");
}

#[test]
fn a_fast_spin_is_not_slowed() {
    // rapier would hold a body to an eighth of a turn a step, 314 rad/s at 400 Hz. Spun at
    // 500 rad/s, it keeps that, and turns as rapier's substeps turn it: 496 rad/s.
    let mut world = World::new(DT);
    let body = world.add(&Blueprint { weightless: true, ..ball() }, at(0.0, 0.0, -10.0));
    let inertia = ball().inertia;
    world.actuate(body, &wrench(DVec3::ZERO, inertia * DVec3::new(0.0, 0.0, 500.0) / DT));
    for _ in 0..10 {
        world.step();
    }
    assert!((turned_at(500.0) - 495.99).abs() < 0.01);
    assert!((motion(&world, body).rates.z - turned_at(500.0)).abs() < 1e-6, "{}", motion(&world, body).rates);
}

/// A multirotor in the air whose rotors have settled on `command`, and its state.
fn settled(world: &mut World, command: &multirotor::Command) -> (Handle, multirotor::State) {
    let settings = multirotor::Settings::default();
    let mut state = multirotor::State::new(&settings).unwrap();
    // A second of the same command settles every rotor: e^(-1/0.02) of each gap is left.
    multirotor::step(&settings, &mut state, &Motion::default(), command, 1.0);
    (world.add(&quad(), at(0.0, 0.0, -10.0)), state)
}

/// Fly a multirotor told `command` for `steps`.
fn fly(world: &mut World, body: Handle, state: &mut multirotor::State, command: &multirotor::Command, steps: usize) {
    let settings = multirotor::Settings::default();
    for _ in 0..steps {
        let actuation = multirotor::step(&settings, state, &motion(world, body), command, DT);
        world.actuate(body, &actuation);
        world.step();
    }
}

#[test]
fn a_multirotor_asked_for_its_weight_hovers_where_it_is() {
    let mut world = World::new(DT);
    let weight = DVec3::new(0.0, 0.0, -3.5 * G);
    let command = multirotor::Command { wrench: Some(Wrench { force: weight, torque: DVec3::ZERO }), rotors: None };
    let (body, mut state) = settled(&mut world, &command);
    fly(&mut world, body, &mut state, &command, 800);
    let hovering = motion(&world, body);
    assert!((hovering.position - DVec3::new(0.0, 0.0, -10.0)).length() < 1e-6, "{}", hovering.position);
    assert!(hovering.velocity.length() < 1e-6, "{}", hovering.velocity);
    assert!((hovering.specific_force - DVec3::new(0.0, 0.0, -G)).length() < 1e-9, "{}", hovering.specific_force);
}

#[test]
fn a_multirotor_with_a_roll_torque_rolls_at_torque_times_time_over_inertia() {
    let mut world = World::new(DT);
    let (torque, inertia) = (0.1, 0.08);
    let weight = DVec3::new(0.0, 0.0, -3.5 * G);
    let push = Wrench { force: weight, torque: DVec3::new(torque, 0.0, 0.0) };
    let command = multirotor::Command { wrench: Some(push), rotors: None };
    let (body, mut state) = settled(&mut world, &command);
    for step in 1..=160 {
        fly(&mut world, body, &mut state, &command, 1);
        let t = step as f64 * DT;
        let rolling = motion(&world, body);
        // About a principal axis, ω × Jω is nothing: the roll rate grows at τ/I and nothing else
        // turns. Its rates are the mean over the step. rapier adds each substep's spin-up before
        // it turns the body by it, so over four substeps of h it turns at the rate it has 3/8 of
        // a step before the step ends, to (ωh)²/12 of it: under 5 · 10⁻⁹ rad/s here.
        let expected = DVec3::new(torque * (t - 3.0 / 8.0 * DT) / inertia, 0.0, 0.0);
        assert!((rolling.rates - expected).length() < 1e-8, "{} at {t} s", rolling.rates);
        let spin_up = world.angular_acceleration(body).unwrap();
        assert!((spin_up - DVec3::new(torque / inertia, 0.0, 0.0)).length() < 1e-9, "{spin_up}");
    }
}

#[test]
fn a_unicycle_at_two_metres_a_second_and_half_a_radian_circles_at_radius_four_on_the_plane() {
    let settings = unicycle::Settings::default();
    let mut world = World::new(DT);
    let body = world.add(&unicycle::blueprint(&settings).unwrap(), at(0.0, 0.0, 0.0));
    let command = unicycle::Command { speed: 2.0, turn_rate: 0.5 };
    let drive = |world: &mut World| {
        let actuation = unicycle::drive(&settings, &motion(world, body), Some(&command), DT);
        world.actuate(body, &actuation);
        world.step();
    };
    // Its speed closes in 0.5 s and its turn in 0.25 s: 10 s is twenty speed times.
    for _ in 0..4000 {
        drive(&mut world);
    }
    let first = motion(&world, body);
    // Turning right at its heading ψ, the centre of its circle is 4 m to its right, (-sin ψ, cos ψ).
    let centre = |moving: &Motion| {
        let heading = moving.attitude * DVec3::X;
        moving.position + 4.0 * DVec3::new(-heading.y, heading.x, 0.0)
    };
    // One full turn takes 2π / 0.5 s.
    for _ in 0..(4.0 * std::f64::consts::PI / DT) as usize {
        drive(&mut world);
        let moving = motion(&world, body);
        // Each step it turns 1.25 mrad while its push stays put in the world: a few of those of
        // the radius, 1 cm, is all the circle may be off.
        let off = (centre(&moving) - centre(&first)).truncate().length();
        assert!(off < 0.01, "the centre of its circle moved {off} m");
        // It rests on the ground, half its height of 0.3 m up, and does not tip.
        assert!((moving.position.z + 0.15).abs() < 1e-12, "{}", moving.position);
        assert!((moving.attitude * DVec3::Z - DVec3::Z).length() < 1e-12, "{}", moving.attitude);
        assert!((moving.velocity.length() - 2.0).abs() < 1e-3, "{}", moving.velocity);
        assert!((moving.rates - DVec3::new(0.0, 0.0, 0.5)).length() < 1e-3, "{}", moving.rates);
    }
}

#[test]
fn a_single_integrator_moves_and_turns_exactly_as_it_is_told() {
    let mut world = World::new(DT);
    let blueprint = single_integrator::blueprint(&single_integrator::Settings::default()).unwrap();
    let body = world.add(&blueprint, at(0.0, 0.0, -1.0));
    let told = single_integrator::Command { linear: DVec3::new(1.0, 2.0, -0.5), angular: DVec3::new(0.0, 0.0, 0.5) };
    for step in 0..400 {
        world.actuate(body, &single_integrator::drive(Some(&told)));
        world.step();
        if step == 0 {
            // Its velocity is set at once, from rest: over the first step it feels all of that,
            // along the axes it had halfway through the step, as it turned from facing north.
            let first = motion(&world, body);
            let facing = DQuat::from_rotation_z(0.5 * turned_at(0.5) * DT);
            let felt = facing.inverse() * (told.linear / DT - DVec3::new(0.0, 0.0, G));
            assert!((first.specific_force - felt).length() < 1e-9, "{}", first.specific_force);
        }
    }
    let moved = motion(&world, body);
    assert!((moved.position - DVec3::new(1.0, 2.0, -1.5)).length() < 1e-9, "{}", moved.position);
    assert!((moved.velocity - told.linear).length() < 1e-12, "{}", moved.velocity);
    // rapier turns a body by 2 atan(ω h / 2) a step of h, not ω h: (ω h)³ / 12 short each step.
    let yaw = moved.attitude.to_euler(glam::EulerRot::ZYX).0;
    assert!((yaw - 0.5).abs() < 400.0 * (0.5 * DT).powi(3) / 12.0, "{yaw}");
    // Its rates are how fast it turned, so they fall short by as much.
    assert!((moved.rates - DVec3::new(0.0, 0.0, turned_at(0.5))).length() < 1e-12, "{}", moved.rates);
    // Gravity does not pull it: it holds its velocity without being told anything but that.
    assert!((moved.specific_force - moved.attitude.inverse() * DVec3::new(0.0, 0.0, -G)).length() < 1e-9);
}

#[test]
fn a_single_integrator_goes_through_the_ground() {
    let mut world = World::new(DT);
    let blueprint = single_integrator::blueprint(&single_integrator::Settings::default()).unwrap();
    let body = world.add(&blueprint, at(0.0, 0.0, -1.0));
    let down = single_integrator::Command { linear: DVec3::new(0.0, 0.0, 1.0), angular: DVec3::ZERO };
    for _ in 0..800 {
        world.actuate(body, &single_integrator::drive(Some(&down)));
        world.step();
    }
    assert!((motion(&world, body).position - DVec3::new(0.0, 0.0, 1.0)).length() < 1e-9);
}

#[test]
fn a_double_integrator_accelerates_and_spins_up_as_it_is_told() {
    let settings = double_integrator::Settings::default();
    let mut world = World::new(DT);
    let body = world.add(&double_integrator::blueprint(&settings).unwrap(), at(0.0, 0.0, -10.0));
    let told = double_integrator::Command { linear: DVec3::new(1.0, -2.0, 0.5), angular: DVec3::new(0.0, 0.0, 0.4) };
    for _ in 0..400 {
        let before = motion(&world, body);
        let actuation = double_integrator::drive(&settings, &before, Some(&told));
        world.actuate(body, &actuation);
        world.step();
        let moving = motion(&world, body);
        // What an accelerometer feels is the acceleration less gravity's, along its own axes as
        // they were halfway through the step.
        let along = halfway(before.attitude, moving.attitude);
        let feels = along.inverse() * (told.linear - DVec3::new(0.0, 0.0, G));
        assert!((moving.specific_force - feels).length() < 1e-9, "{}", moving.specific_force);
        assert!((world.angular_acceleration(body).unwrap() - told.angular).length() < 1e-9);
    }
    let moved = motion(&world, body);
    assert!((moved.velocity - told.linear).length() < 1e-9, "{}", moved.velocity);
    // It turns at 0.4 rad/s after a second, and over the last step at the rate it had 3/8 of a
    // step before (see the multirotor's roll), to (ωh)²/12 of it, 2 · 10⁻⁹ rad/s.
    assert!((moved.rates - told.angular * (1.0 - 3.0 / 8.0 * DT)).length() < 1e-8, "{}", moved.rates);
    // Ahead of ½at² by no more than ½|a|t·dt, as a fall is ahead of ½gt².
    let ahead = (moved.position - DVec3::new(0.0, 0.0, -10.0) - 0.5 * told.linear).length();
    assert!(ahead <= 0.5 * told.linear.length() * DT, "{ahead}");
    let yaw = moved.attitude.to_euler(glam::EulerRot::ZYX).0;
    assert!((yaw - 0.2).abs() <= 0.5 * 0.4 * DT, "{yaw}");
}

#[test]
fn a_weightless_body_at_rest_feels_one_g_upward() {
    // Something holds it up that the world does not show: what it feels is what holds it.
    let mut world = World::new(DT);
    let blueprint = double_integrator::blueprint(&double_integrator::Settings::default()).unwrap();
    let turned = Start::level(DVec3::new(0.0, 0.0, -10.0), 1.0, 0.0);
    let body = world.add(&blueprint, turned);
    for _ in 0..10 {
        world.step();
    }
    let still = motion(&world, body);
    assert_eq!(still.position, DVec3::new(0.0, 0.0, -10.0));
    assert!((still.specific_force - DVec3::new(0.0, 0.0, -G)).length() < 1e-12, "{}", still.specific_force);
}

#[test]
fn a_mount_on_a_body_that_spins_up_and_speeds_up_feels_what_that_place_does() {
    let settings = double_integrator::Settings::default();
    let mut world = World::new(DT);
    let body = world.add(&double_integrator::blueprint(&settings).unwrap(), at(0.0, 0.0, -10.0));
    let place = Mount { position: [0.5, 0.2, -0.1], roll: -0.2, pitch: 0.1, yaw: 0.3 };
    let mut before: Option<Motion> = None;
    for step in 0..400 {
        // It spins up about its front, then about another axis while it still turns about the
        // front: its turning and how that grows are not along one axis.
        let angular = if step < 200 { DVec3::new(2.0, 0.0, 0.0) } else { DVec3::new(0.0, -0.3, 1.0) };
        let told = double_integrator::Command { linear: DVec3::new(1.0, 0.0, 0.5), angular };
        let actuation = double_integrator::drive(&settings, &motion(&world, body), Some(&told));
        world.actuate(body, &actuation);
        world.step();
        let spin_up = world.angular_acceleration(body).unwrap();
        let moving = motion(&world, body);
        // rapier holds the torque still in the world over a step, while the body turns
        // |ω| dt under it.
        let turned = moving.rates.length() * DT * angular.length();
        assert!((spin_up - angular).length() <= 2.0 * turned + 1e-9, "{spin_up} at step {step}");
        let mounted = world.mount(body, &place).unwrap();
        if let Some(before) = before {
            // How the mount's own place and velocity change over the step. A difference over a
            // step is the mean over it, about half a step from its end. Here the mount's
            // acceleration is under 4 m/s², and changes at under 4 m/s³ (|ω|³|r| + 3|ω||α||r|
            // at most), so half a step of either is under half of this.
            let bound = DT * 4.0;
            let went = (mounted.position - before.position) / DT;
            assert!((went - mounted.velocity).length() < bound, "{went} against {}", mounted.velocity);
            // Along the mount's axes as they were halfway through the step, as it says what it
            // feels.
            let along = halfway(before.attitude, mounted.attitude);
            let felt = along.inverse() * ((mounted.velocity - before.velocity) / DT - DVec3::new(0.0, 0.0, G));
            // So too at step 200, where the spin-up changes at once: a mount's velocity is of the
            // moment, and does not lag its place's as the mean of the body's turning would.
            assert!(
                (felt - mounted.specific_force).length() < bound,
                "{felt} against {} at step {step}",
                mounted.specific_force
            );
        }
        before = Some(mounted);
    }
    // By the end it turns at over 1 rad/s.
    assert!(motion(&world, body).rates.length() > 1.0);
}

#[test]
fn a_new_start_puts_the_body_there_at_rest_with_no_spike_in_what_it_feels() {
    let mut world = World::new(DT);
    let body = world.add(&quad(), at(0.0, 0.0, -50.0));
    let spin = wrench(DVec3::ZERO, DVec3::new(0.0, 0.0, 0.5));
    for _ in 0..400 {
        world.actuate(body, &spin);
        world.step();
    }
    assert!(motion(&world, body).velocity.z > 9.0);
    let start = Start::level(DVec3::new(5.0, 5.0, -10.0), 1.0, 0.0);
    world.place(body, start);
    let placed = motion(&world, body);
    assert_eq!((placed.position, placed.velocity, placed.rates), (start.position, DVec3::ZERO, DVec3::ZERO));
    assert!(placed.attitude.angle_between(DQuat::from_rotation_z(1.0)) < 1e-12);
    world.step();
    // It falls freely from rest, and feels nothing. Seen as a change from 9.81 m/s, it would feel
    // nearly 4000 m/s², and its spin of 4.2 rad/s stopping, over 1600 rad/s².
    assert!(motion(&world, body).specific_force.length() < 1e-9, "{}", motion(&world, body).specific_force);
    assert!(world.angular_acceleration(body).unwrap().length() < 1e-9);
}

#[test]
fn a_paused_body_stays_where_it_is_and_carries_on_when_resumed() {
    let settings = double_integrator::Settings::default();
    let mut world = World::new(DT);
    let body = world.add(&double_integrator::blueprint(&settings).unwrap(), at(0.0, 0.0, -10.0));
    let push = double_integrator::Command { linear: DVec3::new(4.0, 0.0, 0.0), angular: DVec3::ZERO };
    for _ in 0..100 {
        world.actuate(body, &double_integrator::drive(&settings, &motion(&world, body), Some(&push)));
        world.step();
    }
    let moving = motion(&world, body);
    assert!((moving.velocity.x - 1.0).abs() < 1e-9);
    world.pause(body, true);
    for _ in 0..100 {
        world.step();
        let paused = motion(&world, body);
        assert_eq!((paused.position, paused.velocity), (moving.position, moving.velocity));
    }
    world.pause(body, false);
    world.step();
    let resumed = motion(&world, body);
    assert!((resumed.position - (moving.position + moving.velocity * DT)).length() < 1e-12);
    // It goes on at the same speed, so it feels only what holds it up.
    assert!((resumed.specific_force - DVec3::new(0.0, 0.0, -G)).length() < 1e-9, "{}", resumed.specific_force);
}

#[test]
fn a_paused_body_is_not_pushed() {
    let mut world = World::new(DT);
    let blueprint = single_integrator::blueprint(&single_integrator::Settings::default()).unwrap();
    let body = world.add(&blueprint, at(0.0, 0.0, -1.0));
    let going = single_integrator::Command { linear: DVec3::new(1.0, 0.0, 0.0), angular: DVec3::ZERO };
    world.actuate(body, &single_integrator::drive(Some(&going)));
    world.step();
    let moving = motion(&world, body);
    world.pause(body, true);
    let faster = single_integrator::Command { linear: DVec3::new(5.0, 0.0, 0.0), ..going };
    world.actuate(body, &single_integrator::drive(Some(&faster)));
    world.step();
    let paused = motion(&world, body);
    assert_eq!((paused.position, paused.velocity), (moving.position, moving.velocity));
}

#[test]
fn a_removed_body_is_gone_and_the_others_carry_on() {
    let mut world = World::new(DT);
    let (gone, kept) = (world.add(&ball(), at(0.0, 0.0, -10.0)), world.add(&ball(), at(0.0, 5.0, -10.0)));
    world.remove(gone);
    world.step();
    assert!(world.motion(gone).is_none() && world.angular_acceleration(gone).is_none());
    assert!(motion(&world, kept).velocity.z > 0.0);
    world.remove(gone);
}

#[test]
fn bodies_asked_to_start_at_the_same_place_start_apart_one_width_east_and_are_not_thrown() {
    let mut world = World::new(DT);
    let bodies: Vec<Handle> = (0..3).map(|_| world.add(&quad(), at(0.0, 0.0, -0.1))).collect();
    // The width of the ball about its centre that holds a box 0.74 by 0.74 by 0.2 m.
    let width = (0.74f64 * 0.74 + 0.74 * 0.74 + 0.2 * 0.2).sqrt();
    for (index, body) in bodies.iter().enumerate() {
        let east = DVec3::new(0.0, index as f64 * width, -0.1);
        assert!((motion(&world, *body).position - east).length() < 1e-12, "body {index}");
    }
    for _ in 0..400 {
        world.step();
    }
    for (index, body) in bodies.iter().enumerate() {
        let resting = motion(&world, *body);
        assert!(resting.velocity.length() < 1e-6, "body {index} goes at {}", resting.velocity);
    }
}

#[test]
fn a_body_asked_to_start_in_the_ground_starts_resting_on_it() {
    let mut world = World::new(DT);
    let buried = world.add(&quad(), at(1.0, 2.0, 0.5));
    let above = world.add(&quad(), at(10.0, 0.0, -5.0));
    assert_eq!(motion(&world, buried).position, DVec3::new(1.0, 2.0, -0.1));
    assert_eq!(motion(&world, above).position, DVec3::new(10.0, 0.0, -5.0));
}

#[test]
fn a_body_asked_to_start_where_a_move_of_its_width_east_does_not_move_it_starts_there() {
    // At 1e17 m east, a move of 0.2 m is lost to rounding: 1e17 + 0.2 is 1e17. Placing the second
    // body must still end, and the world go on.
    let (done, finished) = mpsc::channel();
    std::thread::spawn(move || {
        let mut world = World::new(DT);
        let far = at(0.0, 1e17, -10.0);
        let bodies = [world.add(&ball(), far), world.add(&ball(), far)];
        let east = bodies.map(|body| motion(&world, body).position.y);
        world.step();
        let _ = done.send(east);
    });
    let east = finished.recv_timeout(Duration::from_secs(10)).expect("the world goes on");
    assert_eq!(east, [1e17, 1e17]);
}

#[test]
fn a_start_that_is_not_a_number_is_not_taken() {
    let mut world = World::new(DT);
    let other = world.add(&ball(), at(0.0, 0.0, -10.0));
    let body = world.add(&ball(), at(0.0, 5.0, -10.0));
    for start in [
        Start::level(DVec3::new(f64::NAN, 0.0, -10.0), 0.0, 0.0),
        Start::level(DVec3::new(0.0, f64::INFINITY, -10.0), 0.0, 0.0),
        Start::level(DVec3::new(0.0, 0.0, -10.0), f64::NAN, 0.0),
    ] {
        world.place(body, start);
        assert_eq!(motion(&world, body).position, DVec3::new(0.0, 5.0, -10.0), "{start:?}");
    }
    // Made with one, it starts where a body starts by default: resting on the ground at the origin,
    // and beside any body already there.
    let made = world.add(&ball(), Start::level(DVec3::NAN, 0.0, 0.0));
    let resting = world.add(&ball(), at(0.0, 0.0, 0.0));
    assert_eq!(motion(&world, made).position, DVec3::new(0.0, 0.0, -0.1));
    assert!(motion(&world, resting).position.y > 0.0);
    world.step();
    assert!(world.motion(body).is_some() && world.motion(other).is_some() && world.motion(made).is_some());
}

#[test]
fn a_body_held_to_the_ground_starts_on_it_wherever_it_is_asked_to_start() {
    let mut world = World::new(DT);
    let blueprint = unicycle::blueprint(&unicycle::Settings::default()).unwrap();
    let body = world.add(&blueprint, Start::level(DVec3::new(3.0, 4.0, -2.0), 0.5, 0.0));
    assert_eq!(motion(&world, body).position, DVec3::new(3.0, 4.0, -0.15));
    for _ in 0..100 {
        world.step();
    }
    // Held there, it feels the ground hold it up.
    let resting = motion(&world, body);
    assert_eq!(resting.position, DVec3::new(3.0, 4.0, -0.15));
    assert!((resting.specific_force - DVec3::new(0.0, 0.0, -G)).length() < 1e-9, "{}", resting.specific_force);
}

#[test]
fn a_body_made_again_is_where_it_was_and_goes_as_it_went() {
    let mut world = World::new(DT);
    let body = world.add(&ball(), at(0.0, 0.0, -50.0));
    for _ in 0..100 {
        world.step();
    }
    let before = motion(&world, body);
    let heavier = Blueprint { mass: 2.0, shape: Shape::Ball { radius: 0.2 }, ..ball() };
    world.remake(body, &heavier);
    let after = motion(&world, body);
    assert_eq!((after.position, after.velocity, after.attitude), (before.position, before.velocity, before.attitude));
    world.step();
    // Still falling freely: no jump.
    assert!(motion(&world, body).specific_force.length() < 1e-9);
    // It pushes as the heavier body: 2 N lifts it at 1 m/s² less than g.
    world.actuate(body, &wrench(DVec3::new(0.0, 0.0, -2.0), DVec3::ZERO));
    world.step();
    assert!((motion(&world, body).specific_force - DVec3::new(0.0, 0.0, -1.0)).length() < 1e-9);
}

#[test]
fn a_push_that_is_not_a_number_never_reaches_the_body() {
    let mut world = World::new(DT);
    let body = world.add(&ball(), at(0.0, 0.0, -10.0));
    world.actuate(body, &wrench(DVec3::new(f64::NAN, 0.0, 0.0), DVec3::ZERO));
    world.step();
    assert!(motion(&world, body).specific_force.length() < 1e-9);
    let imposed = world.add(&single_integrator::blueprint(&Default::default()).unwrap(), at(0.0, 5.0, -10.0));
    world.actuate(imposed, &Actuation::Velocity { linear: DVec3::new(f64::INFINITY, 0.0, 0.0), angular: DVec3::ZERO });
    world.step();
    assert_eq!(motion(&world, imposed).position, DVec3::new(0.0, 5.0, -10.0));
}

#[test]
fn a_torque_that_is_not_a_number_takes_its_force_with_it() {
    let mut world = World::new(DT);
    let body = world.add(&ball(), at(0.0, 0.0, -10.0));
    world.actuate(body, &wrench(DVec3::new(1.0, 0.0, 0.0), DVec3::new(f64::NAN, 0.0, 0.0)));
    world.step();
    let falling = motion(&world, body);
    assert!(falling.specific_force.length() < 1e-9 && falling.rates == DVec3::ZERO, "{falling:?}");
}

#[test]
fn a_body_told_its_turning_about_its_own_axes_turns_about_them() {
    // Faced 1 rad to the right of north and told to turn about its own front: in the world's axes,
    // that is about (cos 1, sin 1, 0), not north.
    let mut world = World::new(DT);
    let blueprint = single_integrator::blueprint(&single_integrator::Settings::default()).unwrap();
    let body = world.add(&blueprint, Start::level(DVec3::new(0.0, 0.0, -1.0), 1.0, 0.0));
    let roll = single_integrator::Command { linear: DVec3::ZERO, angular: DVec3::new(0.5, 0.0, 0.0) };
    for _ in 0..400 {
        world.actuate(body, &single_integrator::drive(Some(&roll)));
        world.step();
    }
    let rolled = motion(&world, body);
    assert!((rolled.rates - DVec3::new(turned_at(0.5), 0.0, 0.0)).length() < 1e-12, "{}", rolled.rates);
    let expected = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_x(0.5);
    assert!(rolled.attitude.angle_between(expected) < 1e-6, "{}", rolled.attitude);
}

#[test]
fn a_body_whose_inertia_is_not_along_its_axes_spins_up_as_its_whole_inertia_says() {
    // From rest, a torque τ turns a body up at J⁻¹τ, cross terms and all.
    let inertia = DMat3::from_cols_array_2d(&[[2.0, 0.3, 0.1], [0.3, 1.0, 0.2], [0.1, 0.2, 3.0]]);
    let mut world = World::new(DT);
    let body = world.add(&Blueprint { inertia, weightless: true, ..ball() }, at(0.0, 0.0, -10.0));
    let torque = DVec3::new(1.0, -2.0, 0.5);
    world.actuate(body, &wrench(DVec3::ZERO, torque));
    world.step();
    let expected = inertia.inverse() * torque;
    let spin_up = world.angular_acceleration(body).unwrap();
    // Within the turning it does in the step: (|ω| dt) of it, a few millionths.
    assert!((spin_up - expected).length() < 1e-4 * expected.length(), "{spin_up} against {expected}");
}

#[test]
fn a_body_held_to_the_ground_neither_lifts_nor_tips_however_it_is_pushed() {
    let mut world = World::new(DT);
    let body = world.add(&unicycle::blueprint(&unicycle::Settings::default()).unwrap(), at(0.0, 0.0, 0.0));
    let lift_and_tip = wrench(DVec3::new(0.0, 0.0, -500.0), DVec3::new(20.0, -20.0, 0.0));
    for _ in 0..100 {
        world.actuate(body, &lift_and_tip);
        world.step();
        let held = motion(&world, body);
        assert_eq!(held.position.z, -0.15);
        assert!((held.attitude * DVec3::Z - DVec3::Z).length() < 1e-12, "{}", held.attitude);
    }
}

#[test]
fn a_body_whose_motion_stops_being_a_number_is_taken_out() {
    let inertia = DMat3::from_diagonal(DVec3::new(1.0, 2.0, 3.0));
    let mut world = World::new(DT);
    let body = world.add(&Blueprint { inertia, weightless: true, ..ball() }, at(0.0, 0.0, -10.0));
    let other = world.add(&ball(), at(0.0, 5.0, -10.0));
    // A torque this large turns it so fast that ω × Jω is more than a number can hold.
    let wild = wrench(DVec3::ZERO, DVec3::splat(1e300));
    for _ in 0..3 {
        world.actuate(body, &wild);
        world.step();
    }
    assert!(world.motion(body).is_none(), "{:?}", world.motion(body));
    assert!(motion(&world, other).velocity.z > 0.0);
}

#[test]
fn the_same_world_stepped_twice_gives_the_same_numbers() {
    let run = || {
        let mut world = World::new(DT);
        let tumbling = world.add(&quad(), Start::level(DVec3::new(0.0, 0.0, -2.0), 0.3, 0.0));
        let rolling = world.add(&ball(), at(0.3, 0.2, -3.0));
        let mut seen = Vec::new();
        for step in 0..800 {
            if step < 100 {
                world.actuate(tumbling, &wrench(DVec3::new(1.0, 0.0, 0.0), DVec3::new(0.2, 0.1, 0.0)));
            }
            world.step();
            seen.push((motion(&world, tumbling), motion(&world, rolling)));
        }
        seen
    };
    assert!(run() == run());
}

#[test]
fn a_body_is_as_large_as_the_ball_about_its_centre_that_holds_it() {
    assert!((size(&Shape::Ball { radius: 0.1 }) - 0.2).abs() < 1e-12);
    // Its corners are √(3² + 4² + 12²) = 13 from its centre.
    let half = DVec3::new(3.0, 4.0, 12.0);
    assert!((size(&Shape::Box { half }) - 26.0).abs() < 1e-12);
    // Along its front, the half ball at each end reaches 0.5 + 0.1 from its centre.
    assert!((size(&Shape::Capsule { half_length: 0.5, radius: 0.1 }) - 1.2).abs() < 1e-12);
}

#[test]
fn time_is_the_steps_times_the_step() {
    let mut world = World::new(DT);
    for steps in 1..=1000u32 {
        world.step();
        assert_eq!((world.steps(), world.time()), (u64::from(steps), f64::from(steps) * DT));
    }
    assert_eq!(world.dt(), DT);
}

/// How a body of `blueprint` moves after one step from `start`, pushed over it as `drive` asks.
fn first_state(blueprint: &Blueprint, start: Start, drive: impl Fn(&Motion) -> Actuation) -> Motion {
    let mut world = World::new(DT);
    let body = world.add(blueprint, start);
    world.actuate(body, &drive(&motion(&world, body)));
    world.step();
    motion(&world, body)
}

#[test]
fn a_body_started_at_a_speed_goes_on_from_it_the_way_it_faces_and_feels_no_spike() {
    // Each starts level, facing 0.5 rad to the right of north, and is told nothing. Seen as a change
    // from rest, each would feel its speed over a step: 800 m/s² or more.
    let facing = DQuat::from_rotation_z(0.5);
    let forward = facing * DVec3::X;
    let level = |moved: &Motion| moved.attitude.abs_diff_eq(facing, 1e-12);

    // A double integrator coasts, and feels what holds it up.
    let settings = double_integrator::Settings::default();
    let blueprint = double_integrator::blueprint(&settings).unwrap();
    let start = Start::level(DVec3::new(0.0, 0.0, -10.0), 0.5, 3.0);
    let coasting = first_state(&blueprint, start, |moving| double_integrator::drive(&settings, moving, None));
    assert!((coasting.velocity - 3.0 * forward).length() < 1e-12 && level(&coasting), "{coasting:?}");
    assert!((coasting.specific_force - DVec3::new(0.0, 0.0, -G)).length() < 1e-9, "{coasting:?}");

    // A unicycle on the ground brakes: m (0 − 2)(1 − e^(−dt/0.5)) / dt = −39.90 N, within its grip of
    // 40 N, which over its 10 kg is −3.990 m/s².
    let settings = unicycle::Settings::default();
    let blueprint = unicycle::blueprint(&settings).unwrap();
    let start = Start::level(DVec3::ZERO, 0.5, 2.0);
    let braking = first_state(&blueprint, start, |moving| unicycle::drive(&settings, moving, None, DT));
    let slowing = 2.0 * (1.0 - (-DT / 0.5f64).exp()) / DT;
    assert!((braking.velocity - (2.0 - slowing * DT) * forward).length() < 1e-9 && level(&braking), "{braking:?}");
    assert!((braking.specific_force - DVec3::new(-slowing, 0.0, -G)).length() < 1e-9, "{braking:?}");

    // A multirotor in the air with its rotors still falls, held back by the air: ½ ρ C_d A v² =
    // ½ 1.225 · 2.05 · 0.04 · 5² = 1.256 N, 0.3588 m/s² over its 3.5 kg.
    let settings = multirotor::Settings::default();
    let state = multirotor::State::new(&settings).unwrap();
    let still = multirotor::Command { wrench: None, rotors: None };
    let start = Start::level(DVec3::new(0.0, 0.0, -10.0), 0.5, 5.0);
    let falling =
        first_state(&quad(), start, |moving| multirotor::step(&settings, &mut state.clone(), moving, &still, DT));
    let drag = 0.5 * 1.225 * 2.05 * 0.04 * 25.0 / 3.5;
    let went = (5.0 - drag * DT) * forward + DVec3::new(0.0, 0.0, G * DT);
    assert!((falling.velocity - went).length() < 1e-9 && level(&falling), "{falling:?}");
    assert!((falling.specific_force - DVec3::new(-drag, 0.0, 0.0)).length() < 1e-9, "{falling:?}");
}

#[test]
fn a_new_start_at_a_speed_puts_the_body_there_going_at_it_with_no_spike_in_what_it_feels() {
    let settings = double_integrator::Settings::default();
    let mut world = World::new(DT);
    let body = world.add(&double_integrator::blueprint(&settings).unwrap(), at(0.0, 0.0, -10.0));
    let push = double_integrator::Command { linear: DVec3::new(4.0, 0.0, 0.0), angular: DVec3::new(0.0, 0.0, 1.0) };
    for _ in 0..400 {
        world.actuate(body, &double_integrator::drive(&settings, &motion(&world, body), Some(&push)));
        world.step();
    }
    let start = Start::level(DVec3::new(5.0, 5.0, -20.0), 1.0, 2.0);
    world.place(body, start);
    let placed = motion(&world, body);
    assert_eq!((placed.position, placed.velocity, placed.rates), (start.position, start.velocity, DVec3::ZERO));
    world.actuate(body, &double_integrator::drive(&settings, &placed, None));
    world.step();
    // It coasts on at 2 m/s the way it faces, and feels only what holds it up: not the change from
    // the 4 m/s north and 1 rad/s it went at before.
    let coasting = motion(&world, body);
    assert!((coasting.velocity - DQuat::from_rotation_z(1.0) * DVec3::new(2.0, 0.0, 0.0)).length() < 1e-12);
    assert!((coasting.specific_force - DVec3::new(0.0, 0.0, -G)).length() < 1e-9, "{}", coasting.specific_force);
    assert!(world.angular_acceleration(body).unwrap().length() < 1e-9);
}

#[test]
fn a_start_going_at_a_velocity_that_is_not_a_number_or_turned_by_no_turn_is_not_taken() {
    let mut world = World::new(DT);
    let body = world.add(&ball(), at(0.0, 0.0, -10.0));
    let elsewhere = Start::level(DVec3::new(0.0, 5.0, -10.0), 0.0, 1.0);
    for start in [
        Start { velocity: DVec3::new(f64::NAN, 0.0, 0.0), ..elsewhere },
        Start { velocity: DVec3::new(0.0, f64::INFINITY, 0.0), ..elsewhere },
        Start { attitude: DQuat::from_xyzw(0.0, 0.0, 0.0, 0.0), ..elsewhere },
        Start { attitude: DQuat::from_xyzw(f64::INFINITY, 0.0, 0.0, 1.0), ..elsewhere },
        Start { attitude: DQuat::from_xyzw(0.0, f64::NAN, 0.0, 1.0), ..elsewhere },
    ] {
        world.place(body, start);
        assert_eq!(motion(&world, body).position, DVec3::new(0.0, 0.0, -10.0), "{start:?}");
    }
    // A quaternion of any length between nothing and infinity is the turn it is a multiple of,
    // though the square of its length is more or less than a number can hold.
    let turned = DQuat::from_rotation_z(0.5);
    for scale in [2.0, 1e200, 1e300, 1e-200, 1e-300] {
        world.place(body, Start { attitude: turned * scale, ..elsewhere });
        let placed = motion(&world, body);
        assert!(placed.attitude.abs_diff_eq(turned, 1e-12), "{scale}: {}", placed.attitude);
        world.place(body, at(0.0, 0.0, -10.0));
    }
    // So too when it is put in the world: asked to start in the ground, it starts resting on it,
    // and stays in the world.
    let added = world.add(&quad(), Start { attitude: turned * 1e200, ..at(10.0, 0.0, 0.5) });
    assert!(motion(&world, added).attitude.abs_diff_eq(turned, 1e-12), "{}", motion(&world, added).attitude);
    assert_eq!(motion(&world, added).position, DVec3::new(10.0, 0.0, -0.1));
    world.step();
    assert!(world.motion(added).is_some());
}

#[test]
fn a_body_held_to_the_ground_starts_on_it_level_facing_its_way_with_no_velocity_down_whatever_its_start() {
    // A start may be pitched and climbing, as a fixed wing's is; a body held to the ground takes
    // from it only the way it faces and its velocity along the ground.
    let mut world = World::new(DT);
    let blueprint = unicycle::blueprint(&unicycle::Settings::default()).unwrap();
    let facing = DQuat::from_rotation_z(0.5);
    let start = Start {
        position: DVec3::new(3.0, 4.0, -2.0),
        attitude: facing * DQuat::from_rotation_y(0.3),
        velocity: DVec3::new(1.0, 0.0, 2.0),
    };
    let body = world.add(&blueprint, start);
    let placed = motion(&world, body);
    assert_eq!((placed.position, placed.velocity), (DVec3::new(3.0, 4.0, -0.15), DVec3::new(1.0, 0.0, 0.0)));
    assert!(placed.attitude.abs_diff_eq(facing, 1e-12), "{}", placed.attitude);
    for _ in 0..400 {
        world.step();
        let held = motion(&world, body);
        assert_eq!(held.position.z, -0.15);
        assert!((held.attitude * DVec3::Z - DVec3::Z).length() < 1e-12, "{}", held.attitude);
    }
    // Placed so again, the same.
    world.place(body, start);
    assert_eq!(motion(&world, body).velocity, DVec3::new(1.0, 0.0, 0.0));
    assert!(motion(&world, body).attitude.abs_diff_eq(facing, 1e-12));
}

/// A ball in a world that steps `dt`, falling from 100 m up and spinning about its down at `spin`
/// rad/s: one step of torque starts it, and as its inertia is the same about every axis, nothing
/// changes its spin after.
fn spinning(dt: f64, spin: f64) -> (World, Handle) {
    let mut world = World::new(dt);
    let body = world.add(&ball(), at(0.0, 0.0, -100.0));
    world.actuate(body, &wrench(DVec3::ZERO, ball().inertia * DVec3::new(0.0, 0.0, spin / dt)));
    world.step();
    (world, body)
}

#[test]
fn a_body_turning_steadily_feels_its_push_as_the_mean_over_the_step_along_its_axes_to_the_square_of_the_step() {
    // A ball spinning at 2 rad/s about its down is pushed by 10 N along its own front each step.
    // rapier holds a push still in the world over the step, as the ball faced when the step
    // began, while the ball turns x = ω dt under it. Seen from the axes it turns through, Rz(s),
    // that push averages over the step
    //   (1/x) ∫₀ˣ (cos s, −sin s, 0) ds · 10 m/s² = (sin x / x, −(1 − cos x) / x, 0) · 10 m/s².
    // The change of its velocity over the step, less gravity's, turned by the attitude halfway
    // through the step, is that to (x²/24) · 10 m/s² along its front and x³/48 of it across:
    // 1.7e-4, 4.2e-5 and 1.0e-5 m/s² at 100, 200 and 400 Hz, falling as the step squared.
    // Turned by the attitude at the step's end it is x/2 of it across, 0.1, 0.05 and 0.025 m/s².
    let (spin, push) = (2.0, 10.0);
    for rate in [100.0, 200.0, 400.0] {
        let (mut world, spun) = spinning(1.0 / rate, spin);
        for _ in 0..rate as usize {
            let before = motion(&world, spun);
            world.actuate(spun, &wrench(DVec3::new(push, 0.0, 0.0), DVec3::ZERO));
            world.step();
            let after = motion(&world, spun);
            let x = angle(before.attitude, after.attitude);
            let mean = DVec3::new(x.sin() / x, -(1.0 - x.cos()) / x, 0.0) * push;
            let off = (after.specific_force - mean).length();
            assert!(off < 1.01 * x * x / 24.0 * push, "{} against {mean} at {rate} Hz", after.specific_force);
        }
    }
}

#[test]
fn turning_at_its_rates_for_a_step_takes_a_body_from_the_way_it_faced_to_the_way_it_faces() {
    // So they are the mean of its turning over the step, as a gyroscope sums it. rapier's turning
    // at the step's end is not that: the ball spinning steadily at 2 rad/s turns (ωh)²/12 of that
    // slower, and a body spun up turns over the step at the rate it had 3/8 of a step before the
    // step's end. The tumbler, spun up about its front and then about its right and down, turns
    // about axes that move.
    let (mut world, spun) = spinning(DT, 2.0);
    let inertia = DMat3::from_diagonal(DVec3::new(1.0, 2.0, 3.0));
    let tumbler = world.add(&Blueprint { inertia, weightless: true, ..ball() }, at(0.0, 5.0, -10.0));
    for step in 0..800 {
        let torque = if step < 200 { DVec3::new(2.0, 0.0, 0.0) } else { DVec3::new(0.0, -1.0, 0.5) };
        world.actuate(tumbler, &wrench(DVec3::ZERO, torque));
        let before = [spun, tumbler].map(|body| motion(&world, body));
        world.step();
        for (body, before) in [spun, tumbler].into_iter().zip(before) {
            let after = motion(&world, body);
            let turned = before.attitude * DQuat::from_scaled_axis(after.rates * DT);
            let off = angle(turned, after.attitude);
            assert!(off < 1e-14, "{off} rad from where it faces, at step {step}");
        }
    }
}

#[test]
fn what_a_turning_body_feels_turned_back_by_its_halfway_attitudes_and_summed_with_gravity_is_how_its_velocity_changed()
{
    // So an estimator that takes what an accelerometer reads to hold over each step, along the
    // axes the body had halfway through it, comes to the world's velocity, to rounding. The body
    // is pushed along its own axes while it is spun up about one axis and then about two others.
    // Said along the axes it had at the end of each step instead, what it feels sums to 1 mm/s
    // from it in the second.
    let inertia = DMat3::from_diagonal(DVec3::new(1.0, 2.0, 3.0));
    let mut world = World::new(DT);
    let body = world.add(&Blueprint { inertia, ..ball() }, at(0.0, 0.0, -100.0));
    let start = motion(&world, body).velocity;
    let mut summed = DVec3::ZERO;
    for step in 0..400 {
        let torque = if step < 100 { DVec3::new(2.0, 0.0, 0.0) } else { DVec3::new(0.0, -1.0, 0.5) };
        world.actuate(body, &wrench(DVec3::new(3.0, -1.0, 2.0), torque));
        let before = motion(&world, body);
        world.step();
        let after = motion(&world, body);
        summed += (halfway(before.attitude, after.attitude) * after.specific_force + DVec3::new(0.0, 0.0, G)) * DT;
    }
    let end = motion(&world, body).velocity;
    assert!((start + summed - end).length() < 1e-12, "{} against {end}", start + summed);
}

#[test]
fn a_body_put_somewhere_paused_or_made_again_shows_no_turn_it_did_not_make() {
    // A new start does not turn, and has no step behind it: until it steps it says it turns at
    // nothing and feels nothing, and its first step is from the start's attitude. Seen as a turn
    // from where it faced before, the spinning ball put facing a radian elsewhere would turn at
    // hundreds of rad/s.
    let (mut world, spun) = spinning(DT, 2.0);
    for _ in 0..100 {
        world.step();
    }
    world.place(spun, Start::level(DVec3::new(0.0, 0.0, -50.0), 1.0, 0.0));
    let placed = motion(&world, spun);
    assert_eq!((placed.rates, placed.specific_force), (DVec3::ZERO, DVec3::ZERO));
    world.step();
    assert!(motion(&world, spun).rates.length() < 1e-12, "{}", motion(&world, spun).rates);
    // Paused while it spins it does not move, and resumed it turns on from where it paused.
    world.actuate(spun, &wrench(DVec3::ZERO, ball().inertia * DVec3::new(0.0, 0.0, 2.0 / DT)));
    world.step();
    world.pause(spun, true);
    for _ in 0..100 {
        world.step();
    }
    world.pause(spun, false);
    world.step();
    let spinning_at = DVec3::new(0.0, 0.0, turned_at(2.0));
    assert!((motion(&world, spun).rates - spinning_at).length() < 1e-9, "{}", motion(&world, spun).rates);
    // Made again, heavier, it turns on as it did.
    world.remake(spun, &Blueprint { mass: 2.0, ..ball() });
    world.step();
    assert!((motion(&world, spun).rates - spinning_at).length() < 1e-9, "{}", motion(&world, spun).rates);
    // Held to the ground and asked to start pitched, a body starts level: it shows no turn from
    // the pitch it was asked for.
    let blueprint = unicycle::blueprint(&unicycle::Settings::default()).unwrap();
    let held = world.add(&blueprint, Start { attitude: DQuat::from_rotation_y(0.3), ..at(10.0, 0.0, 0.0) });
    world.step();
    assert!(motion(&world, held).rates.length() < 1e-12, "{}", motion(&world, held).rates);
}

#[test]
fn the_spin_up_a_mount_is_given_is_the_mean_over_the_step_of_its_bodys_along_the_bodys_axes() {
    // A ball turning at 1 rad/s about its front is spun up at 10 rad/s² about its own right.
    // rapier holds the torque still in the world over a step, as the ball faced when the step
    // began, and the ball's inertia is the same about every axis: its turning in the world, ω,
    // grows by R₀ (0, 10, 0) dt a step, exactly. Along its own axes its turning is R⁻¹ω, and
    // the mean over a step of how fast that grows is its change over the step,
    // (R₁⁻¹ω₁ − R₀⁻¹ω₀) / dt. R₁⁻¹(ω₁ − ω₀) / dt, the body turned under ω₀, is off from it by
    // ⅝ dt ω × α with rapier's substeps: 0.016 rad/s² at 400 Hz, and 0.016 m/s² of what a mount
    // a metre in front of the ball's centre feels.
    let inertia = ball().inertia;
    let mut world = World::new(DT);
    let body = world.add(&Blueprint { weightless: true, ..ball() }, at(0.0, 0.0, -10.0));
    world.actuate(body, &wrench(DVec3::ZERO, inertia * DVec3::new(1.0 / DT, 0.0, 0.0)));
    world.step();
    let place = Mount { position: [1.0, 0.0, 0.0], ..Mount::default() };
    let (spin_up, front) = (DVec3::new(0.0, 10.0, 0.0), DVec3::X);
    let mut turning = DVec3::new(1.0, 0.0, 0.0);
    for step in 0..40 {
        let before = motion(&world, body);
        world.actuate(body, &wrench(DVec3::ZERO, inertia * spin_up));
        world.step();
        let after = motion(&world, body);
        let along_before = before.attitude.inverse() * turning;
        turning += before.attitude * spin_up * DT;
        let mean = (after.attitude.inverse() * turning - along_before) / DT;
        let given = world.angular_acceleration(body).unwrap();
        assert!((given - mean).length() < 1e-9, "{given} against {mean} at step {step}");
        // The mount faces the ball's way: it feels the ball's mean, its place swinging at the
        // mean spin-up, and pulled in at the mean rates.
        let felt = after.specific_force + mean.cross(front) + after.rates.cross(after.rates.cross(front));
        let mounted = world.mount(body, &place).unwrap();
        assert!((mounted.specific_force - felt).length() < 1e-9, "{} against {felt}", mounted.specific_force);
    }
}

#[test]
fn a_mounts_velocity_is_of_the_moment_as_its_bodys_is_and_does_not_jump_when_the_spin_up_changes() {
    // A double integrator pushed north and spun up from rest about its down at 10 rad/s² for 40
    // steps, and then at −10: level, its down is the world's, and it turns about it at what the
    // spin-ups have come to, ω. A mount a metre in front of its centre goes at the body's
    // velocity and ω × R r, its place turning at the step's end. Turned at the body's rates, the
    // mean over the step, it would lag by ⅜ α dt × r, 9.4 mm/s, and swing by twice that when the
    // spin-up turns about.
    let settings = double_integrator::Settings::default();
    let mut world = World::new(DT);
    let body = world.add(&double_integrator::blueprint(&settings).unwrap(), at(0.0, 0.0, -10.0));
    let place = Mount { position: [1.0, 0.0, 0.0], ..Mount::default() };
    let (push, mut turning) = (DVec3::new(1.0, 0.0, 0.0), 0.0);
    let mut moved = Vec::new();
    for step in 0..80 {
        let spin_up = if step < 40 { 10.0 } else { -10.0 };
        let told = double_integrator::Command { linear: push, angular: DVec3::new(0.0, 0.0, spin_up) };
        world.actuate(body, &double_integrator::drive(&settings, &motion(&world, body), Some(&told)));
        world.step();
        turning += spin_up * DT;
        let (moving, mounted) = (motion(&world, body), world.mount(body, &place).unwrap());
        let swinging = DVec3::new(0.0, 0.0, turning).cross(moving.attitude * DVec3::X);
        assert!(
            (mounted.velocity - (moving.velocity + swinging)).length() < 1e-12,
            "{} at step {step}",
            mounted.velocity
        );
        moved.push((moving, mounted, spin_up));
    }
    // So it is as near the derivative of its place as the body's velocity is to the derivative
    // of its own. rapier's velocities at a step's end are those of its last substep, which a
    // difference of places over two steps puts h/2 = dt/8 before the step's end: the body's is
    // a dt/8 behind, and the mount's place's turning α dt/8 behind. Such a difference is the
    // derivative to (dt²/6) of the place's third derivative, here under 3|ω||α||r| + |ω|³|r|,
    // 31 m/s³ with ω up to 1 rad/s. Away from where the spin-up changes, it straddles no change.
    let bound = DT * DT / 6.0 * 31.0;
    for (step, three) in moved.windows(3).enumerate().filter(|(step, _)| !(37..=39).contains(step)) {
        let [(_, earlier, _), (moving, mounted, spin_up), (_, later, _)] = three else { unreachable!() };
        let derivative = (later.position - earlier.position) / (2.0 * DT);
        let behind = DT / 8.0 * (push + DVec3::new(0.0, 0.0, *spin_up).cross(moving.attitude * DVec3::X));
        let off = derivative - mounted.velocity - behind;
        assert!(off.length() < bound, "{off} at step {}", step + 1);
    }
}

#[test]
fn a_spin_of_more_than_half_a_turn_a_step_is_read_at_the_rate_it_turns() {
    // At 100 Hz half a turn a step is 314 rad/s. A ball spun at 500 rad/s turns as rapier turns
    // it, 8 atan(500 dt / 8) = 4.47 rad a step, which the shorter way round is 1.81 rad the other
    // way: its rates are 447 rad/s, not −181. Spun at 2000 rad/s it turns 9.52 rad a step, which
    // is nearer 22.1 rad than 9.52 of the 20 rad its turning makes in a step: rapier's own turn is
    // what the way round is taken nearest to, and its rates are 952 rad/s.
    let dt = 1.0 / 100.0;
    for spin in [500.0, 2000.0] {
        let (mut world, spun) = spinning(dt, spin);
        let turns = 8.0 * (spin * dt / 8.0).atan() / dt;
        for step in 0..10 {
            let before = motion(&world, spun);
            world.step();
            let after = motion(&world, spun);
            assert!(
                (after.rates - DVec3::new(0.0, 0.0, turns)).length() < 1e-9 * turns,
                "{} at {spin} rad/s",
                after.rates
            );
            let turned = before.attitude * DQuat::from_scaled_axis(after.rates * dt);
            assert!(angle(turned, after.attitude) < 1e-12, "step {step} at {spin} rad/s");
        }
    }
}
