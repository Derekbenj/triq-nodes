//! The cascade flying the reference vehicle, 3.5 kg with J = diag(0.08, 0.08, 0.12) kg m², on
//! its default settings, at 400 Hz.
//!
//! The vehicle is the plainest rigid body there is: gravity, a thrust along its own up axis, and
//! a torque, as a wrench says. With the thrust or any one torque the wrong way round, two of
//! these flights fail or more.
//!
//! The bounds come from the loops worked out as a linear system, with the attitude taken as
//! instant and the derivative filters left out. North, the position loop asks for 0.5 m/s per
//! m and 0.01 per m s, less 0.1 per m/s, and the velocity loop for 0.1 g per m/s and 0.01 per m,
//! less 0.1 per m/s². With k = 9.81/(1 + 9.81·0.1), the position obeys
//! s⁴ + k(0.1 s + 0.01)(1.1 s² + 0.5 s + 0.01) = 0: a pair at 0.50 rad/s damped 0.43, and the two
//! integrals' slow modes of 11 s and 48 s. Integrated, a 2 m step peaks at 2.46 m after 7 s and
//! is within 0.1 m after 11 s; a shove of 1 m/s carries it 0.98 m, and it is back within 0.02 m
//! after 29 s. The velocity loop alone, s² + 0.1k s + 0.01k = 0, has modes of 2.8 s and 7.2 s and
//! a zero of 10 s, so a velocity asked for is overshot by 12% at 9 s and is within 2.5% after
//! 23 s. East has 1.0 m/s per m and 0.4: 0.71 rad/s damped 0.41. Down has 1.0 m/s per m and
//! 0.4 g per m/s: 1.4 rad/s damped 0.98. Yaw asks for 4 rad/s per rad, less 2 per rad/s,
//! limited to 1 rad/s, of a rate loop that answers in 0.12/0.5 = 0.24 s.
use glam::{DQuat, DVec3};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use triq_algorithm_controllers::{Cascade, CascadeSettings};
use triq_message_types::{ControlCommand, Motion, Wrench, modes};

const MASS: f64 = 3.5;
const INERTIA: DVec3 = DVec3::new(0.08, 0.08, 0.12);
const GRAVITY: f64 = 9.81;
const DT: f64 = 1.0 / 400.0;

/// Where a rigid body is and how fast it moves, along the world's axes; which way it faces; and
/// how fast it turns, about its own.
#[derive(Debug, Clone, Copy)]
struct Body {
    position: DVec3,
    velocity: DVec3,
    attitude: DQuat,
    rates: DVec3,
}

impl Body {
    fn hovering(position: DVec3, yaw: f64) -> Self {
        Self { position, velocity: DVec3::ZERO, attitude: DQuat::from_rotation_z(yaw), rates: DVec3::ZERO }
    }

    /// How fast each part changes: v̇ = g·down + R·force/m, ω̇ = J⁻¹(τ − ω × Jω), q̇ = ½ q ⊗ (ω, 0).
    /// Of the force, only what is along the body's down axis is made.
    fn change(&self, wrench: &Wrench) -> Self {
        let force = DVec3::new(0.0, 0.0, wrench.force[2]);
        let torque = DVec3::from_array(wrench.torque);
        let spin = DQuat::from_xyzw(self.rates.x, self.rates.y, self.rates.z, 0.0);
        Self {
            position: self.velocity,
            velocity: DVec3::Z * GRAVITY + self.attitude * force / MASS,
            attitude: self.attitude * spin * 0.5,
            rates: (torque - self.rates.cross(INERTIA * self.rates)) / INERTIA,
        }
    }

    fn plus(&self, change: &Self, h: f64) -> Self {
        Self {
            position: self.position + change.position * h,
            velocity: self.velocity + change.velocity * h,
            attitude: self.attitude + change.attitude * h,
            rates: self.rates + change.rates * h,
        }
    }

    /// `h` seconds on under a constant wrench, by the classical fourth-order Runge–Kutta method.
    fn step(&mut self, wrench: &Wrench, h: f64) {
        let k1 = self.change(wrench);
        let k2 = self.plus(&k1, h / 2.0).change(wrench);
        let k3 = self.plus(&k2, h / 2.0).change(wrench);
        let k4 = self.plus(&k3, h).change(wrench);
        let mean = k1.plus(&k2, 2.0).plus(&k3, 2.0).plus(&k4, 1.0);
        *self = self.plus(&mean, h / 6.0);
        self.attitude = self.attitude.normalize();
    }

    /// The cascade does not read what an accelerometer would feel.
    fn motion(&self, time: f64) -> Motion {
        Motion {
            time,
            position: self.position.to_array(),
            velocity: self.velocity.to_array(),
            attitude: self.attitude.to_array(),
            rates: self.rates.to_array(),
            specific_force: [0.0; 3],
        }
    }

    fn yaw(&self) -> f64 {
        let front = self.attitude * DVec3::X;
        front.y.atan2(front.x)
    }

    /// The angle between the body's down axis and the world's.
    fn tilt(&self) -> f64 {
        (self.attitude * DVec3::Z).z.clamp(-1.0, 1.0).acos()
    }
}

/// One moment of a flight: its time, the body then, and the wrench it was given.
type Moment = (f64, Body, Wrench);

/// Fly `body` for `seconds` with the default settings, following `command` all along.
fn fly(mut body: Body, command: ControlCommand, seconds: f64) -> Vec<Moment> {
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    let steps = (seconds / DT).round() as usize;
    let mut flight = Vec::with_capacity(steps);
    for n in 0..steps {
        let time = n as f64 * DT;
        let wrench = cascade.step(&body.motion(time), &command, DT).unwrap();
        flight.push((time, body, wrench));
        body.step(&wrench, DT);
    }
    flight
}

fn command(mode: u32, values: [f64; 4]) -> ControlCommand {
    ControlCommand { time: 0.0, mode, values, valid: true }
}

fn after(flight: &[Moment], seconds: f64) -> impl Iterator<Item = &Moment> {
    flight.iter().filter(move |(time, ..)| *time >= seconds)
}

#[test]
fn it_holds_a_position_after_a_shove() {
    // Hovering 5 m up, it is knocked: moving at 1 m/s north and west and 0.5 down, tilted 10°
    // each way and turning. Linear, north is carried 0.98 m and is back within 0.02 m after
    // 29 s; east, faster, goes less far.
    let here = DVec3::new(0.0, 0.0, -5.0);
    let tilted = DQuat::from_rotation_y(-10f64.to_radians()) * DQuat::from_rotation_x(10f64.to_radians());
    let shoved = Body {
        velocity: DVec3::new(1.0, -1.0, 0.5),
        attitude: tilted,
        rates: DVec3::new(0.5, -0.5, 0.2),
        ..Body::hovering(here, 0.0)
    };
    let flight = fly(shoved, command(modes::POSITION_YAW, [0.0, 0.0, -5.0, 0.0]), 35.0);
    let farthest = flight.iter().map(|(_, body, _)| (body.position - here).length()).fold(0.0, f64::max);
    assert!(farthest < 2.0, "{farthest} m away");
    for (time, body, _) in after(&flight, 30.0) {
        assert!((body.position - here).length() < 0.05, "at {time} s: {}", body.position);
        assert!(body.velocity.length() < 0.02, "at {time} s: {}", body.velocity);
        assert!(body.tilt() < 0.01 && body.yaw().abs() < 0.01, "at {time} s: {:?}", body.attitude);
    }
}

#[test]
fn it_steps_two_metres_north_and_settles() {
    let flight =
        fly(Body::hovering(DVec3::new(0.0, 0.0, -5.0), 0.0), command(modes::POSITION_YAW, [2.0, 0.0, -5.0, 0.0]), 30.0);
    let north = flight.iter().map(|(_, body, _)| body.position.x).fold(f64::MIN, f64::max);
    // 2.46 m as a linear system, within 0.1 m after 11 s.
    assert!(north < 2.6, "it reached {north} m north");
    for (time, body, _) in &flight {
        // Tilting to go north, the thrust is raised to hold height, and nothing turns it east.
        assert!((body.position.z + 5.0).abs() < 0.1, "at {time} s: {}", body.position);
        assert!(
            body.position.y.abs() < 1e-6 && body.yaw().abs() < 1e-6,
            "at {time} s: {} {}",
            body.position,
            body.yaw()
        );
        if *time >= 15.0 {
            assert!((body.position.x - 2.0).abs() < 0.1, "at {time} s: {}", body.position);
        }
    }
}

#[test]
fn a_long_step_north_overshoots_no_more_than_a_short_one() {
    // 50 m is far past what the tilt limit lets the loops ask for at once: most of it is flown
    // tilted 25°. As a linear system a step of any size overshoots by 23%. With the velocity
    // loop learning nothing while it asks for more tilt than there is, the long step does no
    // worse; learning there, it overshoots by a third.
    let flight = fly(
        Body::hovering(DVec3::new(0.0, 0.0, -5.0), 0.0),
        command(modes::POSITION_YAW, [50.0, 0.0, -5.0, 0.0]),
        60.0,
    );
    let north = flight.iter().map(|(_, body, _)| body.position.x).fold(f64::MIN, f64::max);
    assert!(north < 50.0 * 1.23, "it reached {north} m north");
}

#[test]
fn it_climbs_five_metres() {
    // The climb is limited by the most thrust, 0.85/0.65 of the weight: 0.31 g upward at most.
    // Five metres at that and as much again to stop take 2.5 s; damped as it is, 8 s is allowed.
    let flight =
        fly(Body::hovering(DVec3::new(0.0, 0.0, -2.0), 0.0), command(modes::POSITION_YAW, [0.0, 0.0, -7.0, 0.0]), 15.0);
    let highest = flight.iter().map(|(_, body, _)| body.position.z).fold(f64::MAX, f64::min);
    assert!(highest > -7.5, "it rose to {highest} m");
    for (time, body, wrench) in &flight {
        assert!(-wrench.force[2] <= MASS * GRAVITY * 0.85 / 0.65 + 1e-9, "at {time} s: {wrench:?}");
        assert!(body.position.truncate().length() < 1e-6, "at {time} s: {}", body.position);
        if *time >= 8.0 {
            assert!((body.position.z + 7.0).abs() < 0.1, "at {time} s: {}", body.position);
        }
    }
}

#[test]
fn it_turns_a_quarter_turn_right() {
    let here = DVec3::new(0.0, 0.0, -5.0);
    let flight = fly(Body::hovering(here, 0.0), command(modes::POSITION_YAW, [0.0, 0.0, -5.0, FRAC_PI_2]), 10.0);
    let furthest = flight.iter().map(|(_, body, _)| body.yaw()).fold(f64::MIN, f64::max);
    assert!(furthest < FRAC_PI_2 + 0.1, "it turned to {furthest} rad");
    for (time, body, _) in &flight {
        assert!((body.position - here).length() < 0.01, "at {time} s: {}", body.position);
        // At most 1 rad/s, and a little more as the rate loop catches up.
        assert!(body.rates.z.abs() < 1.2, "at {time} s: {}", body.rates);
        if *time >= 6.0 {
            assert!((body.yaw() - FRAC_PI_2).abs() < 0.02, "at {time} s: {} rad", body.yaw());
        }
    }
}

#[test]
fn a_turn_through_pi_is_the_turn_it_would_be_anywhere_else() {
    // From 135° to −135° is a quarter turn to the right, through 180°. Half a turn round, it is
    // the turn from −45° to 45°, which crosses nothing. The two are the same at every moment.
    let here = DVec3::new(0.0, 0.0, -5.0);
    let across = fly(
        Body::hovering(here, 3.0 * FRAC_PI_4),
        command(modes::POSITION_YAW, [0.0, 0.0, -5.0, -3.0 * FRAC_PI_4]),
        10.0,
    );
    let plain = fly(Body::hovering(here, -FRAC_PI_4), command(modes::POSITION_YAW, [0.0, 0.0, -5.0, FRAC_PI_4]), 10.0);
    for ((time, crossing, turned), (_, body, wrench)) in across.iter().zip(&plain) {
        // Half a turn apart, less what is left over.
        let left_over = (crossing.yaw() - body.yaw()).rem_euclid(2.0 * PI) - PI;
        assert!(left_over.abs() < 1e-6, "at {time} s: {} rad and {} rad", crossing.yaw(), body.yaw());
        assert!((turned.torque[2] - wrench.torque[2]).abs() < 1e-6, "at {time} s: {turned:?} and {wrench:?}");
    }
    let (_, last, _) = across.last().unwrap();
    assert!((last.yaw() + 3.0 * FRAC_PI_4).abs() < 0.02, "{} rad", last.yaw());
}

#[test]
fn it_reaches_the_velocity_it_is_asked_for() {
    // Facing 2 rad, asked for 2 m/s north and 1 west: as a linear system, 12% over at 9 s and
    // within 2.5% after 23 s.
    let asked = DVec3::new(2.0, -1.0, 0.0);
    let flight = fly(
        Body::hovering(DVec3::new(0.0, 0.0, -5.0), 2.0),
        command(modes::VELOCITY_YAW_RATE, [2.0, -1.0, 0.0, 0.0]),
        30.0,
    );
    let fastest = flight.iter().map(|(_, body, _)| body.velocity.dot(asked) / asked.length()).fold(f64::MIN, f64::max);
    assert!(fastest < 1.15 * asked.length(), "it reached {fastest} m/s");
    for (time, body, _) in after(&flight, 25.0) {
        assert!((body.velocity - asked).length() < 0.1, "at {time} s: {}", body.velocity);
        // No yaw is held: a yaw rate of 0 about the body's own down, tilted both ways at once,
        // still turns its heading a little.
        assert!((body.yaw() - 2.0).abs() < 0.01, "at {time} s: {} rad", body.yaw());
    }
}
