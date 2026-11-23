//! The earth a vehicle moves over: where the world's origin is on it, and places from there.
//!
//! A sensor turns where a body truly is into what it would read, and an estimator turns readings
//! back into where the body is. Both need the same earth, and this is it, as plain arithmetic.
//! `origin.rs` puts the world's flat ground on the globe, `atmosphere.rs` is the standard air over
//! it, and `magnetic.rs` the earth's magnetic field, from the coefficients in `wmm2025.rs`.
mod atmosphere;
mod magnetic;
mod origin;
mod wmm2025;

pub use atmosphere::{Air, air, pressure_altitude};
pub use magnetic::{declination, inclination, magnetic_field};
pub use origin::Origin;

/// What a mass weighs per kilogram, in metres per second squared. The one value everything here uses.
pub const GRAVITY: f64 = 9.81;

/// The WGS84 ellipsoid, the shape of the earth that satellite navigation uses: the radius of its
/// equator in metres, and how much flatter it is from pole to pole (NIMA TR8350.2, table 3.1).
const SEMI_MAJOR_AXIS: f64 = 6_378_137.0;
const FLATTENING: f64 = 1.0 / 298.257_223_563;
/// The ellipsoid's eccentricity squared, e² = f(2 - f): how far it is from a sphere.
const SQUARED_ECCENTRICITY: f64 = FLATTENING * (2.0 - FLATTENING);

/// The radius of the ellipsoid's curve along a meridian, north and south, at a latitude in
/// radians: M = a(1 - e²) / (1 - e² sin² φ)^(3/2). It is shortest at the equator and longest at the
/// poles, where the earth is flattest.
fn meridian_radius(latitude: f64) -> f64 {
    SEMI_MAJOR_AXIS * (1.0 - SQUARED_ECCENTRICITY) / (1.0 - SQUARED_ECCENTRICITY * latitude.sin().powi(2)).powf(1.5)
}

/// The radius of the ellipsoid's curve across a meridian, east and west, at a latitude in
/// radians: N = a / √(1 - e² sin² φ). It is also the length of the line square to the surface
/// from there to the earth's axis, and so a parallel is a circle of radius N cos φ.
fn prime_vertical_radius(latitude: f64) -> f64 {
    SEMI_MAJOR_AXIS / (1.0 - SQUARED_ECCENTRICITY * latitude.sin().powi(2)).sqrt()
}

/// A place on the earth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Place {
    /// Degrees, positive north of the equator.
    pub latitude: f64,
    /// Degrees, positive east of Greenwich.
    pub longitude: f64,
    /// Metres above mean sea level.
    pub altitude: f64,
}

impl Place {
    /// Why this is not a place on the earth, if it is not.
    fn check(&self) -> Result<(), String> {
        if !(-90.0..=90.0).contains(&self.latitude) {
            Err(format!("latitude {}° is not on the earth: a latitude is from -90° to 90°", self.latitude))
        } else if !(-180.0..=180.0).contains(&self.longitude) {
            Err(format!("longitude {}° is not on the earth: a longitude is from -180° to 180°", self.longitude))
        } else if !self.altitude.is_finite() {
            Err(format!("altitude {} m is not a height", self.altitude))
        } else {
            Ok(())
        }
    }
}
