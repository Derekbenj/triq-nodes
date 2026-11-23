//! The sensors of a vehicle, as triq nodes.
//!
//! A sensor hears a body's mounts, rides one of them, and sends what it would read there: the
//! truth, with the errors its settings give it.
mod barometer;
mod gnss;
mod imu;
mod magnetometer;
pub mod noise;
mod riding;

pub use barometer::{Barometer, BarometerSettings};
pub use gnss::{Gnss, GnssSettings};
pub use imu::{Imu, ImuSettings};
pub use magnetometer::{Magnetometer, MagnetometerSettings};
