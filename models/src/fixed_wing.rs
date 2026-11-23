//! A fixed-wing aircraft: a rigid body pushed by the air and by its propeller, as Beard and
//! McLain model it ("Small Unmanned Aircraft", chapter 4) and ROSflight's simulator implements
//! it.
//!
//! The air's force and moment are in `aerodynamics.rs`, the motor and propeller in
//! `propeller.rs`, and what holds it in straight and level flight in `trim.rs`. The air is still.
pub mod aerodynamics;
pub mod propeller;
mod trim;

pub use aerodynamics::{Deflections, Drag, Lateral, Longitudinal};
pub use trim::{Trim, trim};

use crate::{Actuation, Blueprint, FRICTION, Freedom, Motion, Shape, Wrench, not_negative, positive};
use glam::{DMat3, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;

/// A fixed wing's settings. The default is ROSflight's Anaconda, `anaconda_dynamics.yaml`; what
/// is not from it says so.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// Kilograms.
    pub mass: f64,
    /// The inertia tensor about the centre of mass along the body's axes, in kilogram square
    /// metres, row by row. Its products are the tensor's own: the book's Jxz = ∫ x z dm enters
    /// it as −Jxz.
    pub inertia: [[f64; 3]; 3],
    /// Kilograms a cubic metre.
    pub air_density: f64,
    /// Square metres: S.
    pub wing_area: f64,
    /// Metres from tip to tip: b.
    pub wing_span: f64,
    /// Metres from front to back: c.
    pub wing_chord: f64,
    /// Radians, more than 0: the angle of attack α₊ past which the flow leaves the top of the wing,
    /// and its lift gives way to a flat plate's.
    pub stall_angle: f64,
    /// Radians, less than 0: the angle of attack α₋ below which the flow leaves its underside. The
    /// book has −α₀ here, the other's negative; a cambered wing holds on further below its angle of
    /// no lift.
    pub negative_stall_angle: f64,
    /// Per radian: the book's M, how sharply it stalls.
    pub stall_sharpness: f64,
    pub lift: Longitudinal,
    pub drag: Drag,
    /// The pitching moment.
    pub pitch: Longitudinal,
    pub side: Lateral,
    pub roll: Lateral,
    pub yaw: Lateral,
    /// Metres.
    pub propeller_diameter: f64,
    /// C_T0, C_T1 and C_T2: the propeller's thrust coefficient at the advance ratio J is
    /// C_T0 + C_T1 J + C_T2 J².
    pub thrust_coefficients: [f64; 3],
    /// C_Q0, C_Q1 and C_Q2, for its torque coefficient in the same way.
    pub torque_coefficients: [f64; 3],
    /// Volts: what the motor is given at a throttle of 1.
    pub battery_voltage: f64,
    /// Ohms: the motor's.
    pub motor_resistance: f64,
    /// Amperes: what the motor draws turning nothing.
    pub no_load_current: f64,
    /// K_Q, newton metres an ampere: the motor's torque for its current, and in SI units also
    /// its back EMF in volts for its speed in radians a second.
    pub motor_constant: f64,
    /// Radians: how far each surface turns at a command of 1 either way.
    pub max_aileron: f64,
    pub max_elevator: f64,
    pub max_rudder: f64,
    /// Seconds: each surface closes on where it is told to be at the difference over this.
    pub servo_time_constant: f64,
    /// Its length from end to end and its radius, in metres: it collides as a capsule along its
    /// front, of this length and twice this thickness.
    pub length: f64,
    pub radius: f64,
}

impl Default for Settings {
    fn default() -> Self {
        // The yaml's Jx, Jy, Jz and Jxz, in the book's terms.
        let (jx, jy, jz, jxz) = (0.24855, 0.3784, 0.618, 0.06);
        let most = 40f64.to_radians();
        Self {
            mass: 4.5,
            inertia: [[jx, 0.0, -jxz], [0.0, jy, 0.0], [-jxz, 0.0, jz]],
            air_density: 1.2682,
            wing_area: 0.52,
            wing_span: 2.08,
            wing_chord: 0.235,
            // Chosen here, all three: the yaml's 3° is no stall angle, and the reference blends
            // nothing. The most lift is then 1.29 at 8.5°, what a cambered wing of this size makes
            // at its Reynolds number of about 3 · 10⁵, and the least −0.97 at −15.7°, 10.5° below
            // its angle of no lift. The sharpness is twice the yaml's 50, so that the lift is the
            // linear lift to 10⁻⁴ at every speed it cruises at. See the crate's README.
            stall_angle: 0.18,
            negative_stall_angle: -0.30,
            stall_sharpness: 100.0,
            lift: Longitudinal { zero: 0.506, alpha: 5.61, pitch_rate: 7.95, elevator: 0.13 },
            // The yaml's C_D_p, which the reference reads as its parasitic drag, and the 0.9 that
            // the reference writes into its drag as the Oswald factor.
            drag: Drag { parasitic: 0.043, oswald_efficiency: 0.9, pitch_rate: 0.0, elevator: 0.0135 },
            pitch: Longitudinal { zero: 0.135, alpha: -2.74, pitch_rate: -38.21, elevator: -0.99 },
            // The yaml's C_Y_*, C_ell_* and C_n_*: zero is its _O, sideslip its _beta, roll_rate
            // its _p, yaw_rate its _r, aileron its _delta_a and rudder its _delta_r.
            side: Lateral { zero: 0.0, sideslip: -0.98, roll_rate: 0.0, yaw_rate: 0.0, aileron: 0.075, rudder: 0.19 },
            roll: Lateral {
                zero: 0.0,
                sideslip: -0.13,
                roll_rate: -0.51,
                yaw_rate: 0.25,
                aileron: 0.17,
                rudder: 0.0024,
            },
            yaw: Lateral {
                zero: 0.0,
                sideslip: 0.1301,
                roll_rate: -0.0364,
                yaw_rate: -0.1541,
                aileron: -0.011,
                rudder: -0.069,
            },
            propeller_diameter: 0.381,
            thrust_coefficients: [0.06288743, -0.02704452, -0.31320732],
            torque_coefficients: [0.00614891, -0.0106795, -0.011779],
            battery_voltage: 24.0,
            motor_resistance: 0.042,
            no_load_current: 1.5,
            motor_constant: 0.01705,
            max_aileron: most,
            max_elevator: most,
            max_rudder: most,
            servo_time_constant: 0.01,
            // Chosen here, as the reference has no shape: about its fuselage, 1.2 m long and 0.2 m
            // thick. Its wings are not in it.
            length: 1.2,
            radius: 0.1,
        }
    }
}

/// What a fixed wing remembers from one step to the next: where its surfaces are.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct State {
    pub surfaces: Deflections,
}

impl State {
    /// A fixed wing with its surfaces centred, or why these settings cannot be one: the reasons
    /// `blueprint` gives.
    pub fn new(settings: &Settings) -> Result<Self, String> {
        blueprint(settings)?;
        Ok(Self::default())
    }
}

/// What a fixed wing is told, as the wire's `Surfaces` says: each surface from −1 to 1, which is
/// as far as it goes either way, and the throttle from 0 to 1. A positive aileron rolls it right,
/// a positive elevator pitches its nose down, and a positive rudder turns its nose left. The
/// default is what it is given when it hears nothing: surfaces centred, throttle closed.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command {
    pub aileron: f64,
    pub elevator: f64,
    pub rudder: f64,
    pub throttle: f64,
}

/// What a fixed wing is, or why these settings cannot be one.
pub fn blueprint(settings: &Settings) -> Result<Blueprint, String> {
    for (name, value) in [
        ("air_density", settings.air_density),
        ("wing_area", settings.wing_area),
        ("wing_span", settings.wing_span),
        ("wing_chord", settings.wing_chord),
        ("stall_sharpness", settings.stall_sharpness),
        ("propeller_diameter", settings.propeller_diameter),
        // The motor's speed is a root of a quadratic whose first coefficient goes with this.
        ("the first of the torque_coefficients", settings.torque_coefficients[0]),
        ("battery_voltage", settings.battery_voltage),
        ("motor_resistance", settings.motor_resistance),
        ("motor_constant", settings.motor_constant),
        ("servo_time_constant", settings.servo_time_constant),
        ("radius", settings.radius),
    ] {
        positive(name, value)?;
    }
    not_negative("no_load_current", settings.no_load_current)?;
    not_negative("the drag's parasitic", settings.drag.parasitic)?;
    // An Oswald factor is how near the wing comes to the least drag of making lift, which an
    // elliptic wing makes: 1.
    let oswald = settings.drag.oswald_efficiency;
    if !(oswald > 0.0 && oswald <= 1.0) {
        return Err(format!("the drag's oswald_efficiency is {oswald}: it must be more than 0 and no more than 1"));
    }
    // A stall at a right angle or more is no stall: the air is then coming from behind. Nor is a
    // surface turned that far a surface.
    for (name, angle) in [
        ("stall_angle", settings.stall_angle),
        ("max_aileron", settings.max_aileron),
        ("max_elevator", settings.max_elevator),
        ("max_rudder", settings.max_rudder),
    ] {
        if !(angle > 0.0 && angle < FRAC_PI_2) {
            return Err(format!("{name} is {angle} rad: it must be more than 0 and less than π/2"));
        }
    }
    let below = settings.negative_stall_angle;
    if !(below < 0.0 && below > -FRAC_PI_2) {
        return Err(format!("negative_stall_angle is {below} rad: it must be less than 0 and more than −π/2"));
    }
    for (name, parts) in [
        ("lift", &settings.lift.parts()[..]),
        ("drag", &settings.drag.parts()),
        ("pitch", &settings.pitch.parts()),
        ("side", &settings.side.parts()),
        ("roll", &settings.roll.parts()),
        ("yaw", &settings.yaw.parts()),
        ("thrust_coefficients", &settings.thrust_coefficients),
        ("torque_coefficients", &settings.torque_coefficients),
    ] {
        if !parts.iter().all(|part| part.is_finite()) {
            return Err(format!("the {name} coefficients {parts:?} must all be numbers"));
        }
    }
    let (length, radius) = (settings.length, settings.radius);
    Blueprint {
        mass: settings.mass,
        // The settings list it row by row.
        inertia: DMat3::from_cols_array_2d(&settings.inertia).transpose(),
        // A length less than twice the radius is a half length less than nothing, which the
        // blueprint's check refuses.
        shape: Shape::Capsule { half_length: length / 2.0 - radius, radius },
        friction: FRICTION,
        freedom: Freedom::Free,
        weightless: false,
    }
    .checked()
}

/// The wrench on a fixed wing that moves as `motion` does through still air, over a step of `dt`
/// in which its surfaces follow `command`. `None` is what it gets when it has heard nothing
/// lately, and so is a command with a part that is not a number.
///
/// Each surface closes on where it is told to be with a first-order lag, and what the air and the
/// propeller make with the surfaces where they then are is the wrench.
pub fn step(settings: &Settings, state: &mut State, motion: &Motion, command: Option<&Command>, dt: f64) -> Actuation {
    let finite = |command: &&Command| {
        let Command { aileron, elevator, rudder, throttle } = **command;
        [aileron, elevator, rudder, throttle].iter().all(|part| part.is_finite())
    };
    let command = command.filter(finite).copied().unwrap_or_default();
    let aimed = aimed(settings, &command);
    let (now, time_constant) = (&mut state.surfaces, settings.servo_time_constant);
    now.aileron = follow(now.aileron, aimed.aileron, time_constant, dt);
    now.elevator = follow(now.elevator, aimed.elevator, time_constant, dt);
    now.rudder = follow(now.rudder, aimed.rudder, time_constant, dt);
    Actuation::Wrench(pushed(settings, motion, &state.surfaces, command.throttle.clamp(0.0, 1.0)))
}

/// Where `command` tells the surfaces to be: each held from −1 to 1 of its most deflection.
fn aimed(settings: &Settings, command: &Command) -> Deflections {
    Deflections {
        aileron: command.aileron.clamp(-1.0, 1.0) * settings.max_aileron,
        elevator: command.elevator.clamp(-1.0, 1.0) * settings.max_elevator,
        rudder: command.rudder.clamp(-1.0, 1.0) * settings.max_rudder,
    }
}

/// Where a surface is after `dt` of closing on `target` from `now`: a first-order lag, taken
/// exactly as a rotor's speed is, so the same whatever the step. A step of no time, or less,
/// moves nothing.
fn follow(now: f64, target: f64, time_constant: f64, dt: f64) -> f64 {
    now + (target - now) * (1.0 - (-dt.max(0.0) / time_constant).exp())
}

/// What the air and the propeller push a fixed wing with, moving as `motion` does through still
/// air with its surfaces at `surfaces` and its motor at `throttle`.
fn pushed(settings: &Settings, motion: &Motion, surfaces: &Deflections, throttle: f64) -> Wrench {
    // The air is still, so the body goes through it as it goes over the ground.
    let air = motion.attitude.inverse() * motion.velocity;
    let of_air = aerodynamics::wrench(settings, air, motion.rates, surfaces);
    // The propeller's shaft is along the front. It turns clockwise seen from behind, as the
    // reference's does: the motor that turns it rolls the aircraft the other way, to the left.
    let propeller = propeller::at(settings, throttle, air.x);
    Wrench {
        force: of_air.force + DVec3::new(propeller.thrust, 0.0, 0.0),
        torque: of_air.torque - DVec3::new(propeller.torque, 0.0, 0.0),
    }
}
