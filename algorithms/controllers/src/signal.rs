//! ROScopter's signal generator: a known signal into one loop, to tune it.
//!
//! It sends a command in the mode its settings name, with three of the four values held at their
//! defaults and the fourth the default plus a signal that runs from nothing to `magnitude`, peak
//! to peak: a step, a square, a sawtooth, a triangle or a sine. At φ, how far along its period it
//! is, from 0 to less than 1, the signal is `magnitude` times
//!
//! - step: 1, from the first estimate after it is asked for, as ROScopter's is from when it is
//!   toggled;
//! - square: 0 while φ < ½, and 1 from ½;
//! - sawtooth: φ, so that it drops back to 0 at the end of a period and never sends 1;
//! - triangle: 1 − |2φ − 1|;
//! - sine: (1 − cos 2πφ)/2.
//!
//! Each starts at its default, and an edge belongs to what comes after it. Its time is the
//! estimates': φ is the fraction of the periods since its first estimate, or, where they are more
//! than any f64, what the seconds leave over whole periods. A signal is sampled at the estimates'
//! times, so one faster than half their rate aliases: nothing here knows their rate.
mod node;

pub use node::{SignalNode, SignalPorts};

use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;
use triq_message_types::{ControlCommand, modes};

/// The shape of a signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Waveform {
    Step,
    Square,
    Sawtooth,
    Triangle,
    Sine,
}

/// A signal generator's settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SignalSettings {
    /// One of [`modes`]: what the four values are.
    pub mode: u32,
    /// Which of the four values the signal is on, from 0 to 3.
    pub value: usize,
    pub waveform: Waveform,
    /// The four values, in the mode's units. The signal is added to the one it is on.
    pub defaults: [f64; 4],
    /// How far the signal goes from its default, peak to peak, in the value's units. Negative goes
    /// below it.
    pub magnitude: f64,
    /// Hertz: periods a second. More than 0; a step takes no notice of it.
    pub frequency: f64,
}

impl Default for SignalSettings {
    /// ROScopter's step of 1 at 0.2 Hz from defaults of 0, put on the yaw rate of a velocity held
    /// at none: a vehicle in the air turns where it is.
    fn default() -> Self {
        Self {
            mode: modes::VELOCITY_YAW_RATE,
            value: 3,
            waveform: Waveform::Step,
            defaults: [0.0; 4],
            magnitude: 1.0,
            frequency: 0.2,
        }
    }
}

impl SignalSettings {
    /// Why these settings make no signal, if they do not.
    pub fn check(&self) -> Result<(), String> {
        let Self { mode, value, defaults, magnitude, frequency, .. } = *self;
        if modes::name(mode).is_none() {
            return Err(format!("mode is {mode}, which is no mode"));
        }
        if value > 3 {
            return Err(format!("value is {value}: it must be 0, 1, 2 or 3, one of the command's four"));
        }
        if !defaults.iter().all(|default| default.is_finite()) {
            return Err(format!("defaults are {defaults:?}: each must be a number"));
        }
        if !magnitude.is_finite() {
            return Err(format!("magnitude is {magnitude}: it must be a number"));
        }
        if !(defaults[value] + magnitude).is_finite() {
            return Err(format!("the default {} and the magnitude {magnitude} add up to no number", defaults[value]));
        }
        if !(frequency.is_finite() && frequency > 0.0) {
            return Err(format!("frequency is {frequency} Hz: it must be more than 0"));
        }
        Ok(())
    }
}

/// A signal, and when it started.
#[derive(Debug, Clone, PartialEq)]
pub struct SignalGenerator {
    settings: SignalSettings,
    /// The time of the first estimate answered, or of the one the world started again at.
    start: Option<f64>,
    /// The time of the last estimate answered.
    last: Option<f64>,
}

impl SignalGenerator {
    pub fn new(settings: SignalSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self { settings, start: None, last: None })
    }

    /// The command for an estimate of `time`, with that time: none for an estimate of the same
    /// moment as the last. The first estimate, and time that goes back (the world started again),
    /// start the signal; a gap changes nothing, the signal is where its time says. A time that is
    /// not a number, or so far from the start that the seconds between are none, is refused, and
    /// changes nothing.
    pub fn answer(&mut self, time: f64) -> Result<Option<ControlCommand>, String> {
        if !time.is_finite() {
            return Err(format!("an estimate's time is {time}: it must be a number"));
        }
        if self.last == Some(time) {
            return Ok(None);
        }
        let start = match (self.start, self.last) {
            (Some(start), Some(last)) if time > last => start,
            _ => time,
        };
        let elapsed = time - start;
        if !elapsed.is_finite() {
            return Err(format!("an estimate's time is {time}, and the signal started at {start}: too far apart"));
        }
        let SignalSettings { mode, value, waveform, defaults, magnitude, frequency } = self.settings;
        // The periods since the start, and the share of one left over. Where they are more than any
        // f64, the share is what the seconds leave over whole periods, which is never more than one.
        let periods = elapsed * frequency;
        let phase =
            if periods.is_finite() { periods.fract() } else { ((elapsed % (1.0 / frequency)) * frequency).fract() };
        let share = match waveform {
            Waveform::Step => 1.0,
            Waveform::Square => {
                if phase >= 0.5 {
                    1.0
                } else {
                    0.0
                }
            }
            Waveform::Sawtooth => phase,
            Waveform::Triangle => 1.0 - (2.0 * phase - 1.0).abs(),
            Waveform::Sine => (1.0 - (TAU * phase).cos()) / 2.0,
        };
        let mut values = defaults;
        values[value] += magnitude * share;
        (self.start, self.last) = (Some(start), Some(time));
        Ok(Some(ControlCommand { time, mode, values, valid: true }))
    }
}
