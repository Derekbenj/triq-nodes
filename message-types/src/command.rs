//! What a body, or the controller that drives it, is told to do.
//!
//! The axes are those of a [`Motion`](crate::Motion): the world's are north, east and down,
//! and a body's own are front, right and down.
//!
//! Each has a `time`: that of the motion it was worked out from. So how long a loop takes to
//! answer a motion can be read off what it sends back. What is not worked out from a motion,
//! as when a hand on a controller drives a body, leaves it zero. Nothing measures a step of
//! time by it: a body steps by its world's clock, and a controller by the motions it hears.
use crate::Motion;
use triq::prelude::*;

/// A velocity to move at: what a single integrator is driven by.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Velocity")]
pub struct Velocity {
    pub time: f64,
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
    pub time: f64,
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
    pub time: f64,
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
    pub time: f64,
    pub aileron: f64,
    pub elevator: f64,
    pub rudder: f64,
    pub throttle: f64,
}

/// A force and a torque for a body to make with what drives it, in newtons and newton metres:
/// the force along its own axes, and the torque about them through its centre of mass.
///
/// It is what the body's rotors are to do, and nothing of what else acts on it: gravity and
/// drag are not counted. A multirotor pushes upward, against its own down axis, so one that
/// hovers level is asked for the force `[0, 0, -weight]`. That is all the force it can make:
/// what is asked along its front and its right is not made. It makes the torque, as far as
/// its rotors can.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Wrench")]
pub struct Wrench {
    pub time: f64,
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
    pub time: f64,
    /// How many of `throttle` are meant.
    pub count: u32,
    /// For each rotor, in the order the body lists its rotors: from 0, which stops it, to 1,
    /// which is all it has. More throttle is never less thrust. How much thrust a throttle in
    /// between gives is the body's own business, and its settings say.
    pub throttle: [f64; ROTORS],
}

/// What the four values of a [`ControlCommand`] mean. The numbers are those of ROScopter's
/// `ControllerCommand`.
///
/// - A position is metres, and a velocity metres per second, along the world's axes.
/// - Roll, pitch and yaw are the angles that turn the world's axes into the body's: yaw about
///   down, then pitch about the right that leaves, then roll about the front that leaves.
/// - A roll rate, a pitch rate and a yaw rate are radians per second about the body's own
///   front, right and down, as its gyroscope reads them. A yaw rate is not how fast yaw
///   changes: the two are the same only when the body is level.
/// - A throttle runs from 0 to 1 and is thrust as a share of what the controller is told
///   hovers: thrust is the vehicle's weight times throttle over the throttle that hovers.
/// - A thrust is newtons, upward along the body's own axes.
pub mod modes {
    /// North, east and down position, and yaw.
    pub const POSITION_YAW: u32 = 0;
    /// North and east velocity, down position, and yaw rate.
    pub const VELOCITY_ALTITUDE_YAW_RATE: u32 = 1;
    /// Acceleration to the front, to the right and down, and yaw rate. The front and the right
    /// are level, along the body's heading. The accelerations are in g, and gravity is not
    /// counted: all zero asks for the thrust that hovers, and a down of 1 for free fall.
    pub const ACCELERATION_YAW_RATE: u32 = 2;
    /// North, east and down velocity, and yaw rate.
    pub const VELOCITY_YAW_RATE: u32 = 3;
    /// North and east position, down velocity, and yaw.
    pub const POSITION_VERTICAL_VELOCITY_YAW: u32 = 4;
    /// Roll, pitch, yaw, and throttle.
    pub const ATTITUDE_YAW_THROTTLE: u32 = 5;
    /// Roll, pitch, yaw rate, and throttle.
    pub const ATTITUDE_YAW_RATE_THROTTLE: u32 = 6;
    /// Roll rate, pitch rate, yaw rate, and throttle.
    pub const BODY_RATES_THROTTLE: u32 = 7;
    /// Torque about the body's front, right and down in newton metres, and thrust: what a
    /// [`Wrench`](super::Wrench) says, with no loop in between. A controller still holds it
    /// within its limits on torque and thrust, as it does every mode. ROScopter has its mixer's
    /// inputs here.
    pub const WRENCH: u32 = 8;
    /// Roll, pitch, yaw, and thrust.
    pub const ATTITUDE_YAW_THRUST: u32 = 9;
    /// Roll, pitch, yaw rate, and thrust.
    pub const ATTITUDE_YAW_RATE_THRUST: u32 = 10;
    /// Roll rate, pitch rate, yaw rate, and thrust.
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
    pub time: f64,
    /// One of [`modes`].
    pub mode: u32,
    pub values: [f64; 4],
    /// Whether to follow it. One that is not valid tells the controller there is nothing to
    /// hold: it lets go at once, and what it drives stops. That is how whoever sends commands
    /// says the flying is over, as after a landing, and it goes on saying so while that is so.
    /// A sender that goes quiet has failed with the vehicle in the air, and the controller then
    /// brings the vehicle to rest as well as it can by itself and keeps it aloft, for as long
    /// as it takes.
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
    pub time: f64,
    pub reference: AttitudeReference,
    /// An x, y, z, w quaternion that turns the axes to aim for into the world's.
    pub attitude: [f64; 4],
    /// Newtons, upward along the axes to aim for. Never negative.
    pub thrust: f64,
    /// Whether to follow it: as [`ControlCommand::valid`], one that is not valid says the flying
    /// is over, and a sender that goes quiet without it has failed.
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
