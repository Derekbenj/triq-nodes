//! A rigid body with rotors that push it up along its own axes and turn it.
//!
//! What it is told, a wrench, a throttle for each rotor or both, is shared out among the rotors
//! (`allocation.rs`), each rotor's speed follows what it is asked with a lag (`rotor.rs`), and
//! their thrust and torque, with the drag of the air, are the wrench on the body.
pub mod allocation;
pub mod rotor;

pub use rotor::Rotor;

use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_1_SQRT_2;

/// A multirotor's settings. The default is the reference's quadrotor: ROSflight's simulated
/// multirotor, `multirotor_dynamics.yaml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// Kilograms.
    pub mass: f64,
    /// About the centre of mass along the body's axes, in kilogram square metres, row by row.
    pub inertia: [[f64; 3]; 3],
    pub rotors: Vec<Rotor>,
    /// A rotor's thrust is this times its speed squared, in newtons: N s² / rad².
    pub thrust_constant: f64,
    /// The torque it turns the body with is this times its speed squared: N m s² / rad².
    pub torque_constant: f64,
    /// Radians a second: how fast a rotor turns at a throttle of 1. A throttle u asks for u
    /// times this.
    pub top_speed: f64,
    /// Seconds: a rotor's speed closes on what it is asked at the difference over this.
    pub time_constant: f64,
    /// Kilograms a cubic metre.
    pub air_density: f64,
    /// The body's drag is ½ ρ C_d A |v| v against its motion through the air, with this C_d and
    /// this A, in square metres.
    pub drag_coefficient: f64,
    pub area: f64,
    /// Seconds a metre: the rotors' drag is their thrust times this times the body's speed
    /// across their discs, against it.
    pub induced_drag: f64,
    /// Its length, width and height in metres: it collides as a box this size.
    pub size: [f64; 3],
}

impl Default for Settings {
    fn default() -> Self {
        // An X: arms of 0.25 m at 45°, 135°, 225° and 315° from the front toward the right.
        let arm = 0.25 * FRAC_1_SQRT_2;
        let rotor = |x: f64, y: f64, spin: f64| Rotor { position: [x, y, 0.0], spin };
        Self {
            mass: 3.5,
            inertia: [[0.08, 0.0, 0.0], [0.0, 0.08, 0.0], [0.0, 0.0, 0.12]],
            rotors: vec![rotor(arm, arm, -1.0), rotor(-arm, arm, 1.0), rotor(-arm, -arm, -1.0), rotor(arm, -arm, 1.0)],
            // The reference's motor and propeller at full throttle with the air still: see the
            // crate's README and the multirotor tests for how.
            thrust_constant: 5.707498068750692e-5,
            torque_constant: 1.0676952664346183e-6,
            top_speed: 793.4918487973138,
            time_constant: 0.02,
            air_density: 1.225,
            drag_coefficient: 2.05,
            area: 0.04,
            induced_drag: 0.05,
            // Wide enough for 0.381 m propellers at the ends of the arms.
            size: [0.74, 0.74, 0.2],
        }
    }
}
