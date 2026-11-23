//! Putting in a reading of each sensor besides the IMU: from its message to an innovation and its
//! noise, and the filter corrected by it.
use crate::filter::{Filter, Refusal};
use crate::measurements::{self, PressureAnchor};
use crate::model::YAW;
use crate::model::wrapped;
use crate::readings::Reading;
use nalgebra::{SMatrix, SVector, Vector3};
use triq_message_types::{Barometer, Gnss, Magnetometer};
use triq_models::earth::{Origin, Place};

/// How noisy the sensors besides the IMU are, and how far a reading may be from what is expected.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorNoise {
    /// The deviation of a fix's north and east, in metres.
    pub gnss_position: f64,
    /// The deviation of a fix's velocity north, east and down, in m/s.
    pub gnss_velocity: [f64; 3],
    /// The deviation of a pressure, in pascals.
    pub barometer: f64,
    /// The deviation of the field on each of the magnetometer's axes, in tesla.
    pub magnetometer: f64,
    /// The deviation of the heading besides what the field's makes of it, in radians.
    pub heading: f64,
    /// How many standard deviations of its innovation a reading may be from what is expected.
    pub gate: f64,
}

/// Where a reading is put in: the world's origin, the barometer's anchor and the declination.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame<'a> {
    pub origin: &'a Origin,
    pub anchor: &'a PressureAnchor,
    /// Radians, positive east of north.
    pub declination: f64,
}

/// Correct `filter` by `reading`, at the time the filter has been predicted to.
pub fn put_in(filter: &mut Filter, reading: &Reading, frame: &Frame, noise: &SensorNoise) -> Result<(), Refusal> {
    match reading {
        Reading::Gnss(fix) => gnss(filter, fix, frame.origin, noise),
        Reading::Barometer(barometer) => pressure(filter, barometer, frame.anchor, noise),
        Reading::Magnetometer(magnetometer) => heading(filter, magnetometer, frame.declination, noise),
    }
}

/// A fix: north and east from the origin through the origin's map, and the velocity north, east
/// and down, each with its own deviation.
pub fn gnss(filter: &mut Filter, fix: &Gnss, origin: &Origin, noise: &SensorNoise) -> Result<(), Refusal> {
    let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
    let position = origin.position(place).map_err(Refusal::Unusable)?;
    let [north, east, down] = fix.velocity;
    let reading = SVector::<f64, 5>::new(position.x, position.y, north, east, down);
    let expected = measurements::gnss(filter.state());
    let horizontal = noise.gnss_position;
    let [north, east, down] = noise.gnss_velocity;
    let deviations = SVector::<f64, 5>::new(horizontal, horizontal, north, east, down);
    let covariance = SMatrix::<f64, 5, 5>::from_diagonal(&deviations.component_mul(&deviations));
    filter.correct(&(reading - expected.reading), &expected.jacobian, &covariance, noise.gate)
}

/// A pressure, from where the barometer was calibrated.
pub fn pressure(
    filter: &mut Filter,
    barometer: &Barometer,
    anchor: &PressureAnchor,
    noise: &SensorNoise,
) -> Result<(), Refusal> {
    let expected = measurements::pressure(filter.state(), anchor);
    let innovation = SVector::<f64, 1>::new(barometer.pressure - expected.reading[0]);
    let covariance = SMatrix::<f64, 1, 1>::new(noise.barometer.powi(2));
    filter.correct(&innovation, &expected.jacobian, &covariance, noise.gate)
}

/// A field, as the heading it gives with the filter's roll and pitch, less the declination, the
/// short way round from the filter's yaw. Its noise is the field's across the level field, and
/// the heading's own besides.
pub fn heading(
    filter: &mut Filter,
    magnetometer: &Magnetometer,
    declination: f64,
    noise: &SensorNoise,
) -> Result<(), Refusal> {
    let heading = measurements::heading(filter.state(), &Vector3::from(magnetometer.field), declination)
        .map_err(Refusal::Unusable)?;
    let innovation = SVector::<f64, 1>::new(wrapped(heading.heading - filter.state()[YAW]));
    let field = noise.magnetometer * heading.field_sensitivity;
    let covariance = SMatrix::<f64, 1, 1>::new(field * field + noise.heading.powi(2));
    filter.correct(&innovation, &heading.jacobian, &covariance, noise.gate)
}
