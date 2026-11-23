//! Where a world's origin is on the earth, and the flat map that puts the world's places there.
use super::{Place, meridian_radius, prime_vertical_radius};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Where on the earth a world's origin is.
///
/// A satellite receiver and an estimator that share a world are both given it, and must be given
/// the same, so that a position from a fix and a position from the world agree.
///
/// A world is flat, and the earth is not. Around the origin the two are tied by a flat map: a
/// metre north is the same angle of latitude everywhere on it, the one it is at the origin, and
/// a metre east the same angle of longitude. Down is how far below the origin's altitude a place
/// is.
///
/// The map is exact at the origin and strays from the earth as the square of the distance d from
/// it. Its parallels are straight and all as long as the origin's, while the earth's curve away
/// from a straight line east and shrink going north. So a place the map puts d away, at the
/// origin's altitude, is up to d²·tan φ₀/(√3·R) from where the exact ellipsoid has it, measured
/// level, with φ₀ the origin's latitude and R the radius across its meridian, about 6 388 km. The
/// worst is at bearings 54.7° either side of north and of south. At the default origin that is
/// 7.7 cm at 1 km, 0.69 m at 3 km, 7.7 m at 10 km and 770 m at 100 km. It grows with tan φ₀: at
/// 60° it is 15.7 m at 10 km and at 80° 51 m, while at the equator there is none of it, only the
/// next order, 6 mm at 10 km. A place Δh above or below the origin's altitude is besides about
/// d·Δh/R further out or nearer than the map says: 1.6 m at 10 km and 1 km up.
///
/// Within 3.6 km of the default origin, for places near its altitude, the map is under a metre
/// from the earth, which is less than a satellite fix without corrections is commonly off by.
/// The flat world has no curve either: a place at the origin's altitude 10 km away is 7.8 m below
/// the origin's level, which the map does not show.
///
/// A sensor and an estimator that use the same origin agree exactly however far a body goes; what
/// strays is the flat world from the round earth.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Origin {
    /// Degrees, positive north of the equator. Not at a pole, where east has no direction.
    pub latitude: f64,
    /// Degrees, positive east of Greenwich.
    pub longitude: f64,
    /// Metres above mean sea level, from 1 km below it to 11 km above it: where both the standard
    /// air and the magnetic model hold. That takes in all the earth's land, from the shore of the
    /// Dead Sea, about 430 m below sea level, to the top of Everest, 8 849 m above it.
    pub altitude: f64,
}

/// The lowest and highest an origin is, in metres above mean sea level.
const LOWEST: f64 = -1000.0;
const HIGHEST: f64 = 11_000.0;

impl Default for Origin {
    /// Where ROSflight's simulator puts its world, at BYU in Provo, Utah.
    fn default() -> Self {
        Self { latitude: 40.2463724, longitude: -111.6474138, altitude: 1387.0 }
    }
}

impl From<Origin> for Place {
    fn from(origin: Origin) -> Self {
        Self { latitude: origin.latitude, longitude: origin.longitude, altitude: origin.altitude }
    }
}

impl Origin {
    /// Why this origin cannot be used, if it cannot.
    pub fn check(&self) -> Result<(), String> {
        if !(LOWEST..=HIGHEST).contains(&self.altitude) {
            return Err(format!(
                "the origin's altitude is {} m: it must be from 1 km below sea level to 11 km above it",
                self.altitude
            ));
        }
        Place::from(*self).check()?;
        if self.latitude.abs() == 90.0 {
            return Err(format!("the origin is at a pole, latitude {}°, where east has no direction", self.latitude));
        }
        Ok(())
    }

    /// Where `position`, north, east and down from the origin in metres, is on the earth.
    ///
    /// A position past a pole has no place, and nor has one more than half way round the origin's
    /// parallel, east or west: it is nearer the other way round.
    pub fn place(&self, position: DVec3) -> Result<Place, String> {
        self.check()?;
        if !position.is_finite() {
            return Err(format!("position {position} is not a place"));
        }
        let (north, east) = self.radii();
        let latitude = self.latitude + (position.x / north).to_degrees();
        if latitude.abs() > 90.0 {
            return Err(format!("position {position} is past a pole: it is at latitude {latitude}°"));
        }
        let round = position.y / east;
        if round.abs() > PI {
            return Err(format!("position {position} is more than half way round the origin's parallel"));
        }
        let place = Place {
            latitude,
            longitude: across_the_date_line(self.longitude + round.to_degrees()),
            altitude: self.altitude - position.z,
        };
        place.check()?;
        Ok(place)
    }

    /// Where `place` is from the origin: metres north, east and down. The inverse of
    /// [`Origin::place`]: a position that has a place comes back from it, but for rounding in its
    /// last digits.
    pub fn position(&self, place: Place) -> Result<DVec3, String> {
        self.check()?;
        place.check()?;
        let (north, east) = self.radii();
        // The short way round, which may be across the date line.
        let longitude = across_the_date_line(place.longitude - self.longitude);
        Ok(DVec3::new(
            (place.latitude - self.latitude).to_radians() * north,
            longitude.to_radians() * east,
            self.altitude - place.altitude,
        ))
    }

    /// Metres per radian of latitude and of longitude at the origin: the meridian's radius, and
    /// the radius of the origin's parallel, each raised by the origin's altitude.
    fn radii(&self) -> (f64, f64) {
        let latitude = self.latitude.to_radians();
        let north = meridian_radius(latitude) + self.altitude;
        let east = (prime_vertical_radius(latitude) + self.altitude) * latitude.cos();
        (north, east)
    }
}

/// A longitude from -180° to 180°. One already there is left as it is, to keep every digit of it.
fn across_the_date_line(longitude: f64) -> f64 {
    if longitude.abs() > 180.0 { (longitude + 180.0).rem_euclid(360.0) - 180.0 } else { longitude }
}
