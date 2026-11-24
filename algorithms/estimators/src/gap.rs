//! The time from one IMU reading to the next, and a filter predicted across it.
//!
//! An IMU reading is the mean of what the IMU felt over the time since the reading before it, and
//! stands for the IMU's usual interval: the shortest it has had. Past that the time is a gap, of
//! readings that were never sent: the reading before it is held across the gap in their place, as
//! [`Filter::hold`] says, and the reading itself covers its own usual interval at the gap's end.
//! Every prediction is made in steps no longer than the usual interval.
use crate::filter::{Filter, ProcessNoise};
use crate::model::ImuReading;

/// How far past an interval a time may be and be that interval still, as a fraction of it: the
/// rounding of times that are a number of steps of a world is far less, and a reading lost is a
/// whole interval more.
const SLACK: f64 = 1e-6;

/// Whether `seconds` is more than `limit`, past what rounding makes of times.
pub fn longer(seconds: f64, limit: f64) -> bool {
    seconds > limit * (1.0 + SLACK)
}

/// How to cross from the time a filter has reached to an IMU reading: across a gap with the
/// reading before held, and over the reading's own interval at its end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crossing {
    /// Where the gap ends and the reading's own interval begins: where the crossing begins, if
    /// there is no gap.
    gap_ends: f64,
    /// The reading before, held across the gap.
    before: ImuReading,
    reading: ImuReading,
    /// The IMU's usual interval, in seconds; none before it has had two readings.
    usual: Option<f64>,
}

impl Crossing {
    /// From `clock`, the time of the reading `before` (or of a correction made since), to the IMU
    /// reading `reading` of `time`, with the IMU's usual interval.
    pub fn new(clock: f64, before: Option<ImuReading>, usual: Option<f64>, time: f64, reading: ImuReading) -> Self {
        let gap_ends = match (before, usual) {
            (Some(_), Some(usual)) if longer(time - clock, usual) => time - usual,
            _ => clock,
        };
        Self { gap_ends, before: before.unwrap_or(reading), reading, usual }
    }

    /// Predict `filter` from `from` to `to`, within this crossing: across what lies in the gap
    /// with the reading before held, and what lies after with the reading itself, each in steps
    /// no longer than the usual interval. The hold begins with the gap and ends with it.
    pub fn advance(&self, filter: &mut Filter, from: f64, to: f64, noise: &ProcessNoise) -> Result<(), String> {
        let split = self.gap_ends.clamp(from, to);
        // There is a gap only once there is a usual interval.
        if let Some(usual) = self.usual
            && split > from
        {
            if !filter.holding() {
                filter.hold(noise, 1.0 / usual, usual / 2.0);
            }
            self.steps(filter, from, split, &self.before, noise)?;
            if split == self.gap_ends {
                filter.release();
            }
        }
        if to > split {
            self.steps(filter, split, to, &self.reading, noise)?;
        }
        Ok(())
    }

    /// Predict `filter` from `start` to `end` with `reading`, in steps no longer than the usual
    /// interval.
    fn steps(
        &self,
        filter: &mut Filter,
        start: f64,
        end: f64,
        reading: &ImuReading,
        noise: &ProcessNoise,
    ) -> Result<(), String> {
        let steps = self.usual.map_or(1.0, |usual| ((end - start) / usual - SLACK).ceil().max(1.0));
        for _ in 0..steps as usize {
            filter.predict(reading, (end - start) / steps, noise)?;
        }
        Ok(())
    }
}
