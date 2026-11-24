//! How an estimator finds itself: what it gathers while it starts, and the filter and the
//! barometer's anchor it starts from.
use crate::filter::Filter;
use crate::measurements::{self, PressureAnchor};
use crate::model::{Covariance, ImuReading, State};
use crate::readings::Reading;
use nalgebra::Vector3;
use triq_models::earth::{self, Origin, Place};

/// What a start needs, and how sure it is of what it finds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartSettings<'a> {
    pub origin: &'a Origin,
    /// How many pressures it averages, at least.
    pub pressure_readings: u32,
    /// The deviation of each state when it has found itself, in the state's unit.
    pub deviation: &'a [f64; 12],
    /// Radians, positive east of north.
    pub declination: f64,
}

/// The filter an estimator starts with, and where its barometer is calibrated.
#[derive(Debug, Clone, PartialEq)]
pub struct Start {
    pub filter: Filter,
    pub anchor: PressureAnchor,
}

/// What an estimator gathers while it starts: the mean of every reading since it started, and the
/// newest fix's north and east.
///
/// It assumes that the vehicle is still while it starts. Then the accelerometer reads gravity
/// alone, which gives roll and pitch; the gyroscope reads its bias; and the velocity is zero.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Starting {
    readings: u32,
    specific_force: Vector3<f64>,
    rates: Vector3<f64>,
    fixes: u32,
    north_east: (f64, f64),
    altitude: f64,
    pressures: u32,
    pressure: f64,
    fields: u32,
    field: Vector3<f64>,
}

impl Starting {
    pub fn imu(&mut self, reading: &ImuReading) {
        self.readings += 1;
        self.specific_force += reading.specific_force;
        self.rates += reading.rates;
    }

    /// Add a reading to the averages. A fix that is no place from the origin, or above the
    /// standard air, is refused, and says why.
    pub fn take(&mut self, reading: &Reading, origin: &Origin) -> Result<(), String> {
        match reading {
            Reading::Gnss(fix) => {
                let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
                let position = origin.position(place)?;
                earth::air(fix.altitude)?;
                self.fixes += 1;
                self.north_east = (position.x, position.y);
                self.altitude += fix.altitude;
            }
            Reading::Barometer(barometer) => {
                self.pressures += 1;
                self.pressure += barometer.pressure;
            }
            Reading::Magnetometer(magnetometer) => {
                self.fields += 1;
                self.field += Vector3::from(magnetometer.field);
            }
        }
        Ok(())
    }

    /// The start, once there are an IMU reading, a fix, a field and enough pressures. When there
    /// are, but they make no start, why not: a field with nothing level gives no heading, and a
    /// pitch past the filter's limit no filter.
    ///
    /// North and east are the newest fix's. Down is the origin's altitude less the fixes' mean
    /// altitude, and the barometer's mean pressure is anchored there, with the standard air's
    /// slope at that altitude. Roll and pitch are those that turn gravity into the mean specific
    /// force, the yaw is the compass's from the mean field with them, and the gyroscope's bias is
    /// its mean reading. The covariance is the settings' deviations, squared.
    pub fn found(&self, settings: &StartSettings) -> Result<Option<Start>, String> {
        let ready = self.readings > 0 && self.fixes > 0 && self.fields > 0;
        if !ready || self.pressures < settings.pressure_readings {
            return Ok(None);
        }
        let force = self.specific_force / f64::from(self.readings);
        // Still, the accelerometer reads g·(sin θ, −sin φ cos θ, −cos φ cos θ).
        let roll = (-force.y).atan2(-force.z);
        let pitch = force.x.atan2(force.y.hypot(force.z));
        let field = self.field / f64::from(self.fields);
        let yaw = measurements::compass(&field, roll, pitch, settings.declination)?;
        let altitude = self.altitude / f64::from(self.fixes);
        let down = settings.origin.altitude - altitude;
        let slope = earth::air(altitude)?.pressure_slope;
        let (north, east) = self.north_east;
        let bias = self.rates / f64::from(self.readings);
        let state = State::from_iterator(
            [north, east, down, 0.0, 0.0, 0.0, roll, pitch, yaw].into_iter().chain(bias.iter().copied()),
        );
        let variances = settings.deviation.map(|deviation| deviation * deviation);
        let filter = Filter::new(state, Covariance::from_diagonal(&State::from(variances)))?;
        let anchor = PressureAnchor { pressure: self.pressure / f64::from(self.pressures), down, slope };
        Ok(Some(Start { filter, anchor }))
    }
}
