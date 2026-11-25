//! The lock-out, and the way back from it.
//!
//! A filter more than `gate` standard deviations wrong by its own covariance refuses the readings
//! that would put it right. When every reading of a kind has been refused for `lost_after`, the
//! filter, or for pressures the weather, is the one that has changed, not the sensor: the newest
//! fix is taken for where the vehicle is and how it moves, the newest field's heading for its yaw,
//! and the barometer is anchored again at the newest pressures.
use crate::readings::{Kind, Reading};

/// Since when every reading of each kind has been refused, if each has, and the pressures refused
/// since then, each a time and pascals.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LockOut {
    /// At each kind's place in [`Kind`].
    since: [Option<f64>; 3],
    pressures: Vec<(f64, f64)>,
}

impl LockOut {
    /// A reading of `kind` was put in, or taken for the truth: its kind is not locked out, and its
    /// clock starts again.
    pub fn taken(&mut self, kind: Kind) {
        self.since[kind as usize] = None;
        if kind == Kind::Barometer {
            self.pressures.clear();
        }
    }

    /// A reading was refused. If every reading of its kind has been refused for `lost_after`
    /// seconds or more, since when.
    pub fn refused(&mut self, reading: &Reading, lost_after: f64) -> Option<f64> {
        let time = reading.time();
        let since = *self.since[reading.kind() as usize].get_or_insert(time);
        if let Reading::Barometer(barometer) = reading {
            self.pressures.push((time, barometer.pressure));
        }
        (time - since >= lost_after).then_some(since)
    }

    /// The newest `count` pressures refused since they have all been, or as many as there are.
    pub fn newest_pressures(&self, count: usize) -> &[(f64, f64)] {
        &self.pressures[self.pressures.len().saturating_sub(count)..]
    }
}
