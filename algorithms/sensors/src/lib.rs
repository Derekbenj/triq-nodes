//! The sensors of a vehicle, as triq nodes.
//!
//! A sensor hears a body's mounts, rides one of them, and sends what it would read there: the
//! truth, with the errors its settings give it. A mount already says where it is, how it moves
//! and turns, which way it faces and what an accelerometer there feels, along its own axes; a
//! sensor adds only its own errors, and the earth's places, air and magnetic field from
//! `triq_models::earth`.
//!
//! [`offer`] puts this crate's kinds of node on a program's runtime. Each hears `mounts` and
//! sends `reading`:
//!
//! - `imu`, [`ImuNode`]: an [`Imu`] message, the specific force and the rates.
//! - `gnss`, [`GnssNode`]: a [`Gnss`] message, latitude, longitude, altitude and velocity.
//! - `barometer`, [`BarometerNode`]: a [`Barometer`] message, pressure and temperature.
//! - `magnetometer`, [`MagnetometerNode`]: a [`Magnetometer`] message, the field.
//!
//! The arithmetic is in plain structs of the same names, stepped by the mounts they are given:
//! each reads at its own rate in the mounts' time, with errors that `noise.rs` makes from its
//! seed and defines in continuous time, so that they are the same whatever the rate.
//!
//! [`Imu`]: triq_message_types::Imu
//! [`Gnss`]: triq_message_types::Gnss
//! [`Barometer`]: triq_message_types::Barometer
//! [`Magnetometer`]: triq_message_types::Magnetometer
mod barometer;
mod gnss;
mod imu;
mod magnetometer;
pub mod noise;
mod riding;

pub use barometer::{Barometer, BarometerNode, BarometerPorts, BarometerSettings};
pub use gnss::{Gnss, GnssNode, GnssPorts, GnssSettings};
pub use imu::{Imu, ImuNode, ImuPorts, ImuSettings};
pub use magnetometer::{Magnetometer, MagnetometerNode, MagnetometerPorts, MagnetometerSettings};

/// The kinds of node this crate offers.
pub const IMU: &str = "imu";
pub const GNSS: &str = "gnss";
pub const BAROMETER: &str = "barometer";
pub const MAGNETOMETER: &str = "magnetometer";

/// Offer this crate's kinds of node on `runtime`. The runtime runs each on the thread it is
/// placed on: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<ImuNode>(IMU)?;
    runtime.register::<GnssNode>(GNSS)?;
    runtime.register::<BarometerNode>(BAROMETER)?;
    runtime.register::<MagnetometerNode>(MAGNETOMETER)
}
