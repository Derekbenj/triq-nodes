//! One PID loop, as ROScopter's `SimplePID` is: a trapezoid integral, and a derivative of the
//! measurement, not of the error, either filtered or measured.
use serde::{Deserialize, Serialize};

/// The gains and limits of one loop. Each is in the units of the loop's output per unit of its
/// error: per unit for `kp`, per unit-second for `ki`, per unit per second for `kd`.
///
/// A loop that is given in settings is given whole: there is no default for one of its numbers.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PidGains {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    /// Seconds: the time constant of the filter the measurement is differentiated through.
    pub tau: f64,
    /// The least and the most the loop gives.
    pub min: f64,
    pub max: f64,
}

impl PidGains {
    /// Why these gains make no loop, if they do not.
    pub fn check(&self) -> Result<(), String> {
        let Self { kp, ki, kd, tau, min, max } = *self;
        if ![kp, ki, kd].iter().all(|gain| gain.is_finite() && *gain >= 0.0) {
            Err(format!("kp, ki and kd are {kp}, {ki} and {kd}: each must be 0 or more"))
        } else if !(tau.is_finite() && tau > 0.0) {
            // Tustin's rule with no filter at all rings: each step undoes the last.
            Err(format!("tau is {tau} s: it must be more than 0"))
        } else if min.is_nan() || max.is_nan() || min > max {
            Err(format!("min is {min} and max {max}: min must be no more than max"))
        } else {
            Ok(())
        }
    }
}

/// One loop, and what it remembers between steps.
#[derive(Debug, Clone, PartialEq)]
pub struct Pid {
    gains: PidGains,
    /// The error integrated over time, in error units times seconds.
    integral: f64,
    /// How fast the measurement changes: as it was given, or through the filter.
    derivative: f64,
    /// The sample before this one, if the history has one.
    last: Option<Sample>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Sample {
    error: f64,
    measured: f64,
}

impl Pid {
    pub fn new(gains: PidGains) -> Result<Self, String> {
        gains.check()?;
        Ok(Self { gains, integral: 0.0, derivative: 0.0, last: None })
    }

    /// Forget everything: what the integral learned, and the history.
    pub fn reset(&mut self) {
        *self = Self { gains: self.gains, integral: 0.0, derivative: 0.0, last: None };
    }

    /// Forget the history and keep what the integral learned, for a loop that has not run for a
    /// while: the next sample is differentiated and integrated from nothing before it.
    pub fn restart(&mut self) {
        self.derivative = 0.0;
        self.last = None;
    }

    /// The output for a measurement `dt` seconds after the last one, toward `target`.
    ///
    /// `rate`, if it is known, is how fast the measurement changes, and is used in place of the
    /// filtered derivative. The first sample of a history is neither differentiated nor
    /// integrated, and nor is one more than a second after the last: that starts the history
    /// again. A sample that cannot be used, or whose output would not be a number, is refused
    /// and changes nothing.
    pub fn step(&mut self, target: f64, measured: f64, rate: Option<f64>, dt: f64) -> Result<f64, String> {
        let error = target - measured;
        if ![target, measured, error].iter().all(|value| value.is_finite()) || rate.is_some_and(|r| !r.is_finite()) {
            return Err(format!("target {target}, measurement {measured} and rate {rate:?}: each must be a number"));
        }
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("dt is {dt} s: it must be more than 0"));
        }
        let PidGains { kp, ki, kd, tau, min, max } = self.gains;
        let last = self.last.filter(|_| dt <= 1.0);
        let derivative = match (rate, last) {
            (Some(rate), _) => rate,
            // Tustin's rule applied to s / (τs + 1).
            (None, Some(last)) => {
                (2.0 * tau - dt) / (2.0 * tau + dt) * self.derivative
                    + 2.0 / (2.0 * tau + dt) * (measured - last.measured)
            }
            (None, None) => 0.0,
        };
        let integral = match last {
            Some(last) if ki > 0.0 => self.integral + dt / 2.0 * (error + last.error),
            _ => self.integral,
        };
        let output = |integral: f64| kp * error + ki * integral - kd * derivative;
        // An integral step that would take the output further past a limit is not taken. One that
        // brings it back is, even while the output is still at the limit.
        let pushes = (output(integral) > max && integral > self.integral)
            || (output(integral) < min && integral < self.integral);
        let integral = if pushes { self.integral } else { integral };
        let raw = output(integral);
        if ![raw, integral, derivative].iter().all(|value| value.is_finite()) {
            return Err(format!("the output for an error of {error} is {raw}: the gains are too large for it"));
        }
        *self = Self { gains: self.gains, integral, derivative, last: Some(Sample { error, measured }) };
        Ok(raw.clamp(min, max))
    }
}
