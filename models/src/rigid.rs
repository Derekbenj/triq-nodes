//! A free rigid body, stepped by RK4: what the tests fly a model with, in place of a physics
//! engine.
use crate::{Motion, Wrench};
use glam::{DMat3, DQuat, DVec3};

/// How `motion` goes on for `dt` under `wrench`, which is held along the body's axes over the
/// step, and `gravity`, along the world's.
///
/// The body has `mass` and, about its centre of mass, `inertia`, which is positive definite.
/// The motion that comes back has the specific force of the wrench: `force / mass`.
pub fn step(mass: f64, inertia: DMat3, motion: &Motion, wrench: &Wrench, gravity: DVec3, dt: f64) -> Motion {
    let inverse = inertia.inverse();
    let rate = |state: State| State {
        position: state.velocity,
        // A stage's quaternion is a little off unit length: the force is turned by the rotation
        // it stands for.
        velocity: state.attitude.normalize() * wrench.force / mass + gravity,
        // The rates are about the body's own axes, so they turn it from the right.
        attitude: state.attitude * pure(state.rates) * 0.5,
        // Euler's equations: J ω̇ + ω × Jω = τ.
        rates: inverse * (wrench.torque - state.rates.cross(inertia * state.rates)),
    };
    let start =
        State { position: motion.position, velocity: motion.velocity, attitude: motion.attitude, rates: motion.rates };
    let k1 = rate(start);
    let k2 = rate(start.plus(k1, dt / 2.0));
    let k3 = rate(start.plus(k2, dt / 2.0));
    let k4 = rate(start.plus(k3, dt));
    let end = start.plus(k1, dt / 6.0).plus(k2, dt / 3.0).plus(k3, dt / 3.0).plus(k4, dt / 6.0);
    Motion {
        position: end.position,
        velocity: end.velocity,
        attitude: end.attitude.normalize(),
        rates: end.rates,
        specific_force: wrench.force / mass,
    }
}

/// What RK4 steps, and how fast each part of it changes.
#[derive(Clone, Copy)]
struct State {
    position: DVec3,
    velocity: DVec3,
    attitude: DQuat,
    rates: DVec3,
}

impl State {
    /// This, gone on at `rate` for `h`.
    fn plus(self, rate: State, h: f64) -> State {
        State {
            position: self.position + rate.position * h,
            velocity: self.velocity + rate.velocity * h,
            attitude: self.attitude + rate.attitude * h,
            rates: self.rates + rate.rates * h,
        }
    }
}

/// The quaternion with no real part and `v` for the rest.
fn pure(v: DVec3) -> DQuat {
    DQuat::from_xyzw(v.x, v.y, v.z, 0.0)
}
