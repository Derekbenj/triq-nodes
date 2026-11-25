//! What every sensor here does alike: it rides one of a body's mounts, and reads it at its own
//! rate, counted in the time of the mounts it hears.
use triq_message_types::{MOUNTS, Motion, Mounts};

/// Times that are a world's steps times its step are rounded in their last digits, and so a
/// reading due at a step's time may fall a hair before it. A microsecond is far more than that
/// rounding, and far less than any world's step.
pub(crate) const SLACK: f64 = 1e-6;

/// Mount `index` of a body's `mounts`, if the body has it and its numbers are all finite.
pub(crate) fn ride(mounts: &Mounts, index: u32) -> Result<Motion, String> {
    let count = mounts.count.min(MOUNTS as u32);
    let mount = *mounts.get(index).ok_or_else(|| format!("the body has {count} mounts, and no mount {index}"))?;
    let Motion { time, position, velocity, attitude, rates, specific_force } = mount;
    let mut numbers =
        [time].into_iter().chain(position).chain(velocity).chain(attitude).chain(rates).chain(specific_force);
    if !numbers.all(f64::is_finite) {
        return Err(format!("mount {index} is not read: its numbers must all be finite, and it is {mount:?}"));
    }
    Ok(mount)
}

/// Why a sensor cannot ride mount `index` at `hz` readings a second, if it cannot.
pub(crate) fn check_riding(index: u32, hz: f64) -> Result<(), String> {
    if index as usize >= MOUNTS {
        return Err(format!("mount is {index}: a body has at most {MOUNTS} mounts, from 0 to {}", MOUNTS - 1));
    }
    more_than_zero("hz", hz)
}

/// Why `value` cannot be the setting `name`, if it is not a number more than 0.
pub(crate) fn more_than_zero(name: &str, value: f64) -> Result<(), String> {
    if value > 0.0 && value.is_finite() { Ok(()) } else { Err(format!("{name} is {value}: it must be more than 0")) }
}

/// Why `value` cannot be the setting `name`, if it is not a number of 0 or more.
pub(crate) fn not_negative(name: &str, value: f64) -> Result<(), String> {
    if value >= 0.0 && value.is_finite() { Ok(()) } else { Err(format!("{name} is {value}: it must be 0 or more")) }
}

/// When a sensor reads: `hz` times a second of the mounts' time.
///
/// Its readings are on a grid of its period that starts at its first reading. It reads the first
/// mounts at or after each time of the grid, and so when the period is not a whole number of the
/// world's steps its readings come as near the grid as the steps allow, and never drift from it:
/// at 150 Hz on a world of 400 Hz, two readings may be 7.5 ms apart and the next two 5 ms. When
/// the period is shorter than a step it reads every step. After a gap in the mounts, the first
/// mounts after it is read, late, for the last time of the grid in the gap, and the others in the
/// gap have no reading; the grid goes on from where it was.
#[derive(Debug, Clone)]
pub(crate) struct Clock {
    hz: f64,
    /// The time of the last mounts heard.
    heard: Option<f64>,
    /// None until the first reading.
    grid: Option<Grid>,
}

/// Where a sensor's readings fall.
#[derive(Debug, Clone, Copy)]
struct Grid {
    /// The time of the first reading, where the grid starts.
    start: f64,
    /// The time of the last reading.
    last_reading: f64,
    /// How many whole periods after `start` the last reading was: a count, not a time.
    periods_to_last_reading: f64,
}

impl Clock {
    pub(crate) fn new(hz: f64) -> Self {
        Self { hz, heard: None, grid: None }
    }

    /// Whether `time` is before the mounts heard last: the world they are from started again.
    pub(crate) fn went_back(&self, time: f64) -> bool {
        self.heard.is_some_and(|heard| time < heard)
    }

    /// The seconds from the mounts heard last to `time`, before `time` is ticked: none before
    /// any is heard.
    pub(crate) fn since_heard(&self, time: f64) -> f64 {
        self.heard.map_or(0.0, |heard| time - heard)
    }

    /// The seconds since the last reading, if the sensor reads at `time`: 0 for its first.
    pub(crate) fn tick(&mut self, time: f64) -> Option<f64> {
        self.heard = Some(time);
        let Some(grid) = &mut self.grid else {
            self.grid = Some(Grid { start: time, last_reading: time, periods_to_last_reading: 0.0 });
            return Some(0.0);
        };
        let periods = ((time - grid.start + SLACK) * self.hz).floor();
        if periods <= grid.periods_to_last_reading {
            return None;
        }
        let since = time - grid.last_reading;
        grid.last_reading = time;
        grid.periods_to_last_reading = periods;
        Some(since)
    }
}
