//! Estimators of how a vehicle moves, as triq nodes.
//!
//! An estimator hears a vehicle's sensors and sends its estimate as a `Motion`: what a body
//! sends as the truth about itself, so that whatever hears one can hear the other.
//!
//! [`offer`] puts this crate's kinds of node on a program's runtime:
//!
//! - `estimator_roscopter`, [`RoscopterNode`]: hears `imu`, `gnss`, `barometer` and
//!   `magnetometer`, sends `estimate` and `status`. Its height is the barometer's, from where it
//!   started.
//! - `estimator_gps_height`, [`GpsHeightNode`]: the same ports and settings, and the same
//!   estimator but for its height, which it has from the barometer and the GPS's altitude both.
//!   Either may stand where the other does.
//!
//! The arithmetic is in plain modules an estimator is built of: [`model`] is the state and how
//! it moves with an IMU reading, [`measurements`] what each other sensor should read, [`filter`]
//! the prediction and the correction, and [`corrections`] each sensor's; [`starting`] is how an
//! estimator finds itself, and [`report`] what it sends, and how sure it is against the truth. What
//! an estimator of this filter does with time is in [`gap`], the time between IMU readings,
//! [`readings`], the readings held until the IMU reaches them, and [`lockout`], the way back when
//! every reading of a kind is refused; [`settings`] are what every such estimator takes.
//! [`Roscopter`] is ROScopter's estimator made of them, as a plain struct.
pub mod corrections;
pub mod filter;
pub mod gap;
pub mod lockout;
pub mod measurements;
pub mod model;
pub mod readings;
pub mod report;
mod roscopter;
pub mod settings;
pub mod starting;
pub mod waiting;

pub use roscopter::{Answer, GpsHeightNode, Roscopter, RoscopterNode, RoscopterPorts, RoscopterSettings};

/// The kind of node a [`Roscopter`] is.
pub const ROSCOPTER: &str = "estimator_roscopter";

/// The kind of node a [`Roscopter`] that has its down from the GPS's altitude too is.
pub const GPS_HEIGHT: &str = "estimator_gps_height";

/// Offer this crate's kinds of node on `runtime`. The runtime runs each on the thread it is
/// placed on: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<RoscopterNode>(ROSCOPTER)?;
    runtime.register::<GpsHeightNode>(GPS_HEIGHT)
}
