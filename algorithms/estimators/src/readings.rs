//! The readings of the sensors besides the IMU, as an estimator holds them until the IMU reading
//! that reaches their time, and how many of each it has refused.
use triq_message_types::{Barometer, Gnss, Magnetometer};

/// A reading of one of the sensors besides the IMU.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Reading {
    Gnss(Gnss),
    Barometer(Barometer),
    Magnetometer(Magnetometer),
}

/// The kinds of reading, in the order ROScopter puts in readings of one time: the magnetometer,
/// then the barometer, then the fix. Each kind's place in that order is also where the estimator
/// keeps the time of the last of it taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    Magnetometer,
    Barometer,
    Gnss,
}

impl Reading {
    pub fn time(&self) -> f64 {
        match self {
            Self::Gnss(reading) => reading.time,
            Self::Barometer(reading) => reading.time,
            Self::Magnetometer(reading) => reading.time,
        }
    }

    pub fn kind(&self) -> Kind {
        match self {
            Self::Gnss(_) => Kind::Gnss,
            Self::Barometer(_) => Kind::Barometer,
            Self::Magnetometer(_) => Kind::Magnetometer,
        }
    }

    /// Whether it can be a reading at all: every number of it finite, and a pressure more than
    /// nothing.
    pub fn is_usable(&self) -> bool {
        match self {
            Self::Gnss(fix) => [fix.time, fix.latitude, fix.longitude, fix.altitude]
                .into_iter()
                .chain(fix.velocity)
                .all(f64::is_finite),
            Self::Barometer(barometer) => {
                barometer.pressure > 0.0
                    && [barometer.time, barometer.pressure, barometer.temperature].into_iter().all(f64::is_finite)
            }
            Self::Magnetometer(magnetometer) => {
                [magnetometer.time].into_iter().chain(magnetometer.field).all(f64::is_finite)
            }
        }
    }
}

/// How many readings of each kind an estimator has refused.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Refused {
    pub gnss: u64,
    pub barometer: u64,
    pub magnetometer: u64,
}

impl Refused {
    /// Count one more of `kind`.
    pub fn one(&mut self, kind: Kind) {
        match kind {
            Kind::Gnss => self.gnss += 1,
            Kind::Barometer => self.barometer += 1,
            Kind::Magnetometer => self.magnetometer += 1,
        }
    }
}
