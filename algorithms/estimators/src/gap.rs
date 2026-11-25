//! The time from one IMU reading to the next, and a filter predicted across it.
//!
//! An IMU reading is the mean of what the IMU felt over the time since the reading before it, and
//! is taken for that, whatever the interval, unless readings were lost: a gap, an interval of more
//! than twice the usual one, is of readings that were never sent. The reading before it is held
//! across the gap in their place, as [`Filter::hold`] says, and the reading itself covers the
//! usual interval at the gap's end. Every prediction is made in steps no longer than the usual
//! interval.
use crate::filter::{Filter, ProcessNoise};
use crate::model::ImuReading;
use std::collections::VecDeque;

/// How many of the IMU's last intervals the usual one is the middle of.
const INTERVALS: usize = 9;

/// How far past an interval a time may be and be that interval still, as a fraction of it: the
/// rounding of times that are a number of steps of a world is far less, and a reading lost is a
/// whole interval more.
const SLACK: f64 = 1e-6;

/// Whether `seconds` is more than `limit`, past what rounding makes of times.
pub fn longer(seconds: f64, limit: f64) -> bool {
    seconds > limit * (1.0 + SLACK)
}

/// The IMU's usual interval: the middle one of its last nine intervals between readings, or of
/// fewer while it has had fewer, and of an even number the shorter of the two in the middle. One
/// odd interval, a reading lost or one that came a moment after the last, does not move it; an
/// IMU whose rate does not divide the world's, and whose intervals are uneven, has its middle one;
/// and an IMU that comes to read at another rate has that rate's within five readings.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Usual {
    /// The oldest first.
    intervals: VecDeque<f64>,
}

impl Usual {
    /// Count the interval of `seconds` before a reading taken.
    pub fn add(&mut self, seconds: f64) {
        if self.intervals.len() == INTERVALS {
            self.intervals.pop_front();
        }
        self.intervals.push_back(seconds);
    }

    /// The usual interval, in seconds, once there has been one.
    pub fn interval(&self) -> Option<f64> {
        let mut sorted: Vec<f64> = self.intervals.iter().copied().collect();
        sorted.sort_by(f64::total_cmp);
        sorted.get(sorted.len().checked_sub(1)? / 2).copied()
    }

    /// Whether `seconds` between two readings is a gap: more than twice the usual interval, past
    /// what rounding makes of times. Twice, because an IMU whose rate does not divide the world's
    /// reads up to twice its shortest interval apart: 300 Hz on a world of 400 Hz reads 2.5 ms and
    /// 5 ms apart. Nothing is a gap before there is a usual interval.
    pub fn gap(&self, seconds: f64) -> bool {
        self.interval().is_some_and(|usual| longer(seconds, 2.0 * usual))
    }
}

/// How to cross from the time a filter has reached to an IMU reading: across a gap with the
/// reading before held, and over the reading's own interval at its end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crossing {
    /// Where the gap ends and the reading's own interval begins: where the crossing begins, if
    /// there is no gap.
    gap_ends: f64,
    /// The reading before, held across the gap, and the seconds it stood for, over which it moved
    /// the state already.
    before: ImuReading,
    before_span: f64,
    reading: ImuReading,
    /// The IMU's usual interval, in seconds; none before it has had two readings.
    usual: Option<f64>,
}

impl Crossing {
    /// From `clock`, the time of the reading `before`, to the IMU reading `reading` of `time`, with
    /// the IMU's usual interval before it. `before` is the reading and the seconds it stood for. A
    /// reading after a gap stands for the usual interval at the gap's end, and any other for its
    /// whole interval.
    pub fn new(clock: f64, before: Option<(ImuReading, f64)>, usual: &Usual, time: f64, reading: ImuReading) -> Self {
        let gap_ends = match (before, usual.interval()) {
            (Some(_), Some(interval)) if usual.gap(time - clock) => time - interval,
            _ => clock,
        };
        let (before, before_span) = before.unwrap_or((reading, 0.0));
        Self { gap_ends, before, before_span, reading, usual: usual.interval() }
    }

    /// The seconds the reading stands for, which it moves the state over: those from the gap's end,
    /// or the reading before, to its `time`.
    pub fn span(&self, time: f64) -> f64 {
        time - self.gap_ends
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
                // A reading before that stood for no time, the one that started the estimator,
                // is taken for one of the usual interval.
                let span = if self.before_span > 0.0 { self.before_span } else { usual };
                filter.hold(noise, span);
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
