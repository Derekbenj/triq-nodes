//! What a body, or the controller that drives it, is told to do.
//!
//! The axes are those of a [`Motion`](crate::Motion): the world's are north, east and down,
//! and a body's own are front, right and down.
use crate::Motion;
use triq::prelude::*;

/// A velocity to move at: what a single integrator is driven by.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Velocity")]
pub struct Velocity {
    /// Metres per second, along the world's axes.
    pub linear: [f64; 3],
    /// Radians per second, about the body's own axes.
    pub angular: [f64; 3],
}

/// An acceleration to move with: what a double integrator is driven by.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Acceleration")]
pub struct Acceleration {
    /// Metres per second squared, along the world's axes.
    pub linear: [f64; 3],
    /// Radians per second squared, about the body's own axes.
    pub angular: [f64; 3],
}

/// How fast to drive and to turn: what a unicycle is driven by.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Drive")]
pub struct Drive {
    /// Metres per second, forward.
    pub speed: f64,
    /// Radians per second. Positive turns to the right, seen from above.
    pub turn_rate: f64,
}

/// Where a fixed wing's control surfaces and throttle are set.
///
/// A surface runs from -1 to 1, which is as far as it goes either way. Positive aileron rolls
/// to the right, positive elevator pitches the nose down, and positive rudder turns the nose
/// to the left. Throttle runs from 0 to 1.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Surfaces")]
pub struct Surfaces {
    pub aileron: f64,
    pub elevator: f64,
    pub rudder: f64,
    pub throttle: f64,
}

/// A force and a torque on a body, along and about its own axes, in newtons and newton metres.
///
/// A multirotor pushes upward, which is against its own down axis: a thrust of 30 N is the
/// force `[0, 0, -30]`.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Wrench")]
pub struct Wrench {
    pub force: [f64; 3],
    pub torque: [f64; 3],
}

/// The most rotors a [`Rotors`] has room for.
pub const ROTORS: usize = 8;

/// How hard each rotor of a multirotor is driven: what a firmware sends its motors.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Rotors")]
pub struct Rotors {
    /// How many of `throttle` are meant.
    pub count: u32,
    /// From 0 to 1 for each rotor, in the order the body lists its rotors.
    pub throttle: [f64; ROTORS],
}

/// What the four values of a [`ControlCommand`] mean. The numbers are those of ROScopter's
/// `ControllerCommand`.
///
/// Positions are metres and velocities metres per second along the world's axes. Angles are
/// radians and rates radians per second. A throttle runs from 0 to 1, and the controller is
/// told which throttle hovers. A thrust is newtons, upward.
pub mod modes {
    /// North, east, down, yaw.
    pub const POSITION_YAW: u32 = 0;
    /// North velocity, east velocity, down position, yaw rate.
    pub const VELOCITY_ALTITUDE_YAW_RATE: u32 = 1;
    /// Front, right and down acceleration in g, along the body's heading, and yaw rate.
    pub const ACCELERATION_YAW_RATE: u32 = 2;
    /// North, east and down velocity, yaw rate.
    pub const VELOCITY_YAW_RATE: u32 = 3;
    /// North, east, down velocity, yaw.
    pub const POSITION_VERTICAL_VELOCITY_YAW: u32 = 4;
    /// Roll, pitch, yaw, throttle.
    pub const ATTITUDE_YAW_THROTTLE: u32 = 5;
    /// Roll, pitch, yaw rate, throttle.
    pub const ATTITUDE_YAW_RATE_THROTTLE: u32 = 6;
    /// Roll rate, pitch rate, yaw rate, throttle.
    pub const BODY_RATES_THROTTLE: u32 = 7;
    /// Roll, pitch and yaw torque in newton metres, thrust.
    pub const WRENCH: u32 = 8;
    /// Roll, pitch, yaw, thrust.
    pub const ATTITUDE_YAW_THRUST: u32 = 9;
    /// Roll, pitch, yaw rate, thrust.
    pub const ATTITUDE_YAW_RATE_THRUST: u32 = 10;
    /// Roll rate, pitch rate, yaw rate, thrust.
    pub const BODY_RATES_THRUST: u32 = 11;

    const NAMES: [&str; 12] = [
        "position, yaw",
        "velocity, altitude, yaw rate",
        "acceleration, yaw rate",
        "velocity, yaw rate",
        "position, vertical velocity, yaw",
        "attitude, yaw, throttle",
        "attitude, yaw rate, throttle",
        "body rates, throttle",
        "wrench",
        "attitude, yaw, thrust",
        "attitude, yaw rate, thrust",
        "body rates, thrust",
    ];

    /// What a mode is called; `None` for a number that is no mode.
    pub fn name(mode: u32) -> Option<&'static str> {
        NAMES.get(mode as usize).copied()
    }
}

/// What a controller is to hold: four values, and the mode that says what they are.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("ControlCommand")]
pub struct ControlCommand {
    /// The time of the motion this was worked out from.
    pub time: f64,
    /// One of [`modes`].
    pub mode: u32,
    pub values: [f64; 4],
    /// Whether to follow it. One that is not valid tells the controller there is nothing to hold.
    pub valid: bool,
}

/// The attitude a path alone asks of a multirotor, and how that attitude is changing.
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("AttitudeReference")]
pub struct AttitudeReference {
    /// An x, y, z, w quaternion that turns the axes the body should have into the world's.
    pub attitude: [f64; 4],
    /// Radians per second, about the axes the body should have.
    pub rates: [f64; 3],
    /// Radians per second squared, about the same axes.
    pub angular_acceleration: [f64; 3],
    /// Newtons, upward along those axes. Never negative.
    pub thrust: f64,
}

/// What an attitude controller is to hold.
///
/// `reference` is what the path asks for, were the body exactly on it: it is smooth, and its
/// rates are what the controller feeds forward. `attitude` and `thrust` are what to aim at
/// now, with the correction for where the body really is: they are not smooth, and nothing is
/// fed forward from how they change.
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("AttitudeCommand")]
pub struct AttitudeCommand {
    /// The time of the motion this was worked out from.
    pub time: f64,
    pub reference: AttitudeReference,
    /// An x, y, z, w quaternion that turns the axes to aim for into the world's.
    pub attitude: [f64; 4],
    /// Newtons, upward along the axes to aim for. Never negative.
    pub thrust: f64,
    /// Whether to follow it.
    pub valid: bool,
}

impl Default for AttitudeReference {
    fn default() -> Self {
        Self { attitude: Motion::ORIGIN.attitude, rates: [0.0; 3], angular_acceleration: [0.0; 3], thrust: 0.0 }
    }
}

impl Default for AttitudeCommand {
    fn default() -> Self {
        let reference = AttitudeReference::default();
        Self { time: 0.0, reference, attitude: reference.attitude, thrust: 0.0, valid: false }
    }
}
