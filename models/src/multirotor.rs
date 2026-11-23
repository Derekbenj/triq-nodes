//! A rigid body with rotors that push it up along its own axes and turn it.
//!
//! What it is told, a wrench, a throttle for each rotor or both, is shared out among the rotors
//! (`allocation.rs`), each rotor's speed follows what it is asked with a lag (`rotor.rs`), and
//! their thrust and torque, with the drag of the air, are the wrench on the body.
pub mod allocation;
pub mod rotor;

pub use rotor::Rotor;

use crate::{Actuation, Blueprint, FRICTION, Freedom, Motion, Shape, Wrench, not_negative, positive};
use allocation::Allocation;
use glam::{DMat3, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_1_SQRT_2;

/// A multirotor's settings. The default is the reference's quadrotor: ROSflight's simulated
/// multirotor, `multirotor_dynamics.yaml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// Kilograms.
    pub mass: f64,
    /// About the centre of mass along the body's axes, in kilogram square metres, row by row.
    pub inertia: [[f64; 3]; 3],
    pub rotors: Vec<Rotor>,
    /// A rotor's thrust in newtons is this times its speed squared: N s² / rad².
    pub thrust_constant: f64,
    /// The torque in newton metres it turns the body with is this times its speed squared.
    pub torque_constant: f64,
    /// Radians a second: how fast a rotor turns at a throttle of 1. A throttle u asks for u
    /// times this.
    pub top_speed: f64,
    /// Seconds: a rotor's speed closes on what it is asked at the difference over this.
    pub time_constant: f64,
    /// Kilograms a cubic metre.
    pub air_density: f64,
    /// The body's drag coefficient C_d: its drag is ½ ρ C_d A |v| v against its motion through
    /// the air.
    pub drag_coefficient: f64,
    /// Square metres: the area A it meets the air with.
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
            // Chosen here, as the reference has none. Its motor turning a rotor of 0.0004 kg m², the
            // inertia flightstack's example configurations give one, settles about hover in
            // J / (K_Q² / R + 2 k_Q ω) = 0.019 s.
            time_constant: 0.02,
            air_density: 1.225,
            drag_coefficient: 2.05,
            area: 0.04,
            induced_drag: 0.05,
            // Chosen here, as the reference has none: wide enough for 0.381 m propellers at the
            // ends of the arms.
            size: [0.74, 0.74, 0.2],
        }
    }
}

/// What a multirotor remembers from one step to the next, made for its settings. A state is
/// used with the settings it was made from: other settings need a state of their own.
#[derive(Debug, Clone, PartialEq)]
pub struct State {
    /// How fast each rotor turns, in radians a second, in the order of the settings' rotors.
    pub speeds: Vec<f64>,
    /// How the settings' rotors share out a wrench.
    allocation: Allocation,
}

impl State {
    /// A multirotor with every rotor stopped, or why these settings cannot be one: the reasons
    /// `blueprint` gives.
    pub fn new(settings: &Settings) -> Result<Self, String> {
        blueprint(settings)?;
        Ok(Self { speeds: vec![0.0; settings.rotors.len()], allocation: Allocation::new(settings)? })
    }
}

/// What a multirotor is told: a wrench, a throttle for each rotor, both, or neither.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command<'a> {
    /// What its rotors are to make, on top of what the throttles make.
    pub wrench: Option<Wrench>,
    /// From 0, which asks a rotor for nothing, to 1, which asks for its top speed, in the order
    /// of the settings' rotors. A throttle that is not a number, or none at all, is 0: that
    /// rotor makes only what the wrench asks of it.
    pub rotors: Option<&'a [f64]>,
}

/// What a multirotor is, or why these settings cannot be one.
pub fn blueprint(settings: &Settings) -> Result<Blueprint, String> {
    if settings.rotors.is_empty() {
        return Err("a multirotor needs rotors".to_owned());
    }
    for (index, rotor) in settings.rotors.iter().enumerate() {
        if rotor.spin.abs() != 1.0 {
            return Err(format!(
                "rotor {index}'s spin is {}: it must be 1, clockwise seen from above, or -1",
                rotor.spin
            ));
        }
        if !rotor.position.iter().all(|place| place.is_finite()) {
            return Err(format!("rotor {index}'s position {:?} must be a place", rotor.position));
        }
    }
    positive("thrust_constant", settings.thrust_constant)?;
    positive("torque_constant", settings.torque_constant)?;
    positive("top_speed", settings.top_speed)?;
    positive("time_constant", settings.time_constant)?;
    not_negative("air_density", settings.air_density)?;
    not_negative("drag_coefficient", settings.drag_coefficient)?;
    not_negative("area", settings.area)?;
    not_negative("induced_drag", settings.induced_drag)?;
    Allocation::new(settings)?;
    Blueprint {
        mass: settings.mass,
        // The settings list it row by row.
        inertia: DMat3::from_cols_array_2d(&settings.inertia).transpose(),
        shape: Shape::Box { half: DVec3::from_array(settings.size) / 2.0 },
        friction: FRICTION,
        freedom: Freedom::Free,
        weightless: false,
    }
    .checked()
}

/// The wrench on a multirotor that moves as `motion` does, over a step of `dt` in which its
/// rotors follow `command`. `state` was made from `settings`.
///
/// Throttles are thrusts to start from, the wrench is shared out on top of them, each rotor
/// closes on the speed that makes its share, and what the rotors then make, with the drag of
/// still air, is the wrench.
pub fn step(settings: &Settings, state: &mut State, motion: &Motion, command: &Command, dt: f64) -> Actuation {
    let (thrust_constant, top_speed) = (settings.thrust_constant, settings.top_speed);
    let throttles = command.rotors.unwrap_or_default();
    let base: Vec<f64> = (0..settings.rotors.len())
        .map(|index| {
            let throttle = throttles.get(index).copied().filter(|throttle| throttle.is_finite()).unwrap_or(0.0);
            thrust_constant * (throttle.clamp(0.0, 1.0) * top_speed).powi(2)
        })
        .collect();
    let thrusts = state.allocation.thrusts(&base, command.wrench.as_ref());
    let mut made = Wrench::default();
    for ((rotor, speed), thrust) in settings.rotors.iter().zip(&mut state.speeds).zip(thrusts) {
        // A rotor makes thrust t at the speed √(t / k_T).
        *speed = rotor::lag(*speed, (thrust / thrust_constant).sqrt(), settings.time_constant, dt);
        let pushed = rotor::wrench(rotor, *speed, thrust_constant, settings.torque_constant);
        made.force += pushed.force;
        made.torque += pushed.torque;
    }
    // All of the force so far is the rotors' thrust, upward.
    made.force += drag(settings, motion.attitude.inverse() * motion.velocity, -made.force.z);
    Actuation::Wrench(made)
}

/// How still air holds back a body going `air` through it, along the body's axes, while its
/// rotors make `thrust`.
fn drag(settings: &Settings, air: DVec3, thrust: f64) -> DVec3 {
    let body = -0.5 * settings.air_density * settings.drag_coefficient * settings.area * air.length() * air;
    // A rotor going across its disc is held back the more the harder it pushes.
    let rotors = -thrust * settings.induced_drag * DVec3::new(air.x, air.y, 0.0);
    body + rotors
}
