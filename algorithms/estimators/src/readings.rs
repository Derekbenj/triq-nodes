//! The readings of the sensors besides the IMU, as an estimator holds them until the IMU reading
//! that reaches their time, and how many of each it has refused.
use triq_message_types::{Barometer, Gnss, Magnetometer};

/// How far ahead of the newest IMU reading heard a reading of another sensor may be held, in
/// seconds. The sensors read a body at the same times and send at once, so the IMU readings up
/// to a reading come with it; one further ahead of every IMU reading heard is left over from a
/// world that started again, and would otherwise be put in when the new world's time reached it.
/// It is refused.
pub const FURTHEST_AHEAD: f64 = 0.1;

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

/// The readings an estimator holds, in time order and at one time in [`Kind`]'s, until the IMU
/// reading that reaches their time; and how many of each it has refused.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Held {
    readings: Vec<Reading>,
    /// The time of the last reading of each kind held, at its place in [`Kind`], to pass over one
    /// that comes twice.
    last: [Option<f64>; 3],
    /// The time of the newest IMU reading heard, stepped to or not.
    newest: Option<f64>,
    pub refused: Refused,
}

impl Held {
    /// Hear of an IMU reading of `time`, before stepping to it, as a node that takes several at
    /// once does: a reading held up to [`FURTHEST_AHEAD`] past it is not refused while the
    /// estimator steps through the IMU readings before it.
    pub fn heard(&mut self, time: f64) {
        if time.is_finite() {
            self.newest = Some(self.newest.map_or(time, |newest| newest.max(time)));
        }
    }

    /// Hold a reading in time order. One that cannot be a reading is refused; one of the same
    /// time as the last of its kind is passed over.
    pub fn hold(&mut self, reading: Reading) {
        let kind = reading.kind();
        if !reading.is_usable() {
            self.refused.one(kind);
            return;
        }
        let last = &mut self.last[kind as usize];
        if *last == Some(reading.time()) {
            return;
        }
        *last = Some(reading.time());
        let place = self.readings.partition_point(|held| (held.time(), held.kind()) <= (reading.time(), kind));
        self.readings.insert(place, reading);
    }

    /// The readings up to the IMU reading of `time`, in order, to put in. Those held more than
    /// [`FURTHEST_AHEAD`] past the newest IMU reading heard, this one among them, are refused.
    pub fn reached(&mut self, time: f64) -> Vec<Reading> {
        self.heard(time);
        let newest = self.newest.unwrap_or(time);
        let beyond = self.readings.partition_point(|held| held.time() <= newest + FURTHEST_AHEAD);
        for held in self.readings.drain(beyond..) {
            self.refused.one(held.kind());
        }
        let reached = self.readings.partition_point(|held| held.time() <= time);
        self.readings.drain(..reached).collect()
    }
}
