//! One rotor of a multirotor: how its speed follows what it is asked, and what it makes.
use crate::Wrench;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// One rotor: where it is on the body and which way it turns. The constants it makes thrust
/// and torque with are the multirotor's, the same for all of its rotors.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rotor {
    /// From the body's centre of mass, along its axes, in metres. It pushes along the body's up.
    pub position: [f64; 3],
    /// Which way it turns, seen from above: 1 clockwise, -1 counter-clockwise. That is the sign
    /// of its turning about the body's down.
    pub spin: f64,
}

impl Rotor {
    /// The sign of the torque it turns the body with, about down. The air holds its blades
    /// back, and the motor that keeps them turning pushes the body the other way.
    pub fn reaction(&self) -> f64 {
        -self.spin
    }
}

/// How fast a rotor turns after `dt` of closing on `target` from `speed`, with
/// `time_constant`: a first-order lag, taken exactly, so the same whatever the step. A step of
/// no time, or less, changes nothing.
pub fn lag(speed: f64, target: f64, time_constant: f64, dt: f64) -> f64 {
    speed + (target - speed) * (1.0 - (-dt.max(0.0) / time_constant).exp())
}

/// What a rotor turning at `speed`, in radians a second, makes about the body's centre of mass:
/// `thrust_constant` ω² upward where it is, and `torque_constant` ω² against its spin.
pub fn wrench(rotor: &Rotor, speed: f64, thrust_constant: f64, torque_constant: f64) -> Wrench {
    let squared = speed * speed;
    let force = DVec3::new(0.0, 0.0, -thrust_constant * squared);
    let reaction = DVec3::new(0.0, 0.0, rotor.reaction() * torque_constant * squared);
    Wrench { force, torque: DVec3::from_array(rotor.position).cross(force) + reaction }
}
