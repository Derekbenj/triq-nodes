//! What the sensors of a vehicle read.
//!
//! Each reading has the time it was taken at: seconds since the world it was taken in
//! started, as a [`Motion`](crate::Motion) has. A sensor's own axes are front, right and down.
use triq::prelude::*;

/// What an inertial measurement unit reads.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Imu")]
pub struct Imu {
    pub time: f64,
    /// What the accelerometer feels, in metres per second squared along the sensor's axes: its
    /// acceleration less gravity's. Level and at rest that is `[0, 0, -9.81]`.
    pub acceleration: [f64; 3],
    /// How fast the gyroscope turns, in radians per second about the sensor's axes.
    pub angular_rate: [f64; 3],
}

/// What a satellite receiver reads.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Gnss")]
pub struct Gnss {
    pub time: f64,
    /// Degrees, positive north of the equator.
    pub latitude: f64,
    /// Degrees, positive east of Greenwich.
    pub longitude: f64,
    /// Metres above mean sea level.
    pub altitude: f64,
    /// Metres per second, north, east and down.
    pub velocity: [f64; 3],
    /// How good the fix is: 0 for none, 2 for a fix without height, 3 for one with it.
    pub fix: u32,
}

/// What a barometer reads.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Barometer")]
pub struct Barometer {
    pub time: f64,
    /// Pascals.
    pub pressure: f64,
    /// Kelvin.
    pub temperature: f64,
}

/// What a magnetometer reads.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Magnetometer")]
pub struct Magnetometer {
    pub time: f64,
    /// The earth's magnetic field in tesla, along the sensor's axes.
    pub field: [f64; 3],
}
