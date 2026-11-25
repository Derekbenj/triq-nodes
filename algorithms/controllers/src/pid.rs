//! One PID loop, as ROScopter's `SimplePID` is: a trapezoid integral, and a derivative of the
//! measurement, not of the error, either filtered or measured.
use serde::{Deserialize, Serialize};

/// The gains and limits of one loop. Each is in the units of the loop's output per unit of its
/// error: per unit for `kp`, per unit-second for `ki`, per unit per second for `kd`.
///
/// A loop that is given in settings is given whole: there is no default for one of its gains or
/// its filter. A limit left out, or null, is no limit.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PidGains {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    /// Seconds: the time constant of the filter the measurement is differentiated through. 0 is
    /// no filter.
    pub tau: f64,
    /// The least and the most the loop gives.
    pub min: Option<f64>,
    pub max: Option<f64>,
}

impl PidGains {
    /// Why these gains make no loop, if they do not.
    pub fn check(&self) -> Result<(), String> {
        let Self { kp, ki, kd, tau, min, max } = *self;
        let (least, most) = self.limits();
        if ![kp, ki, kd].iter().all(|gain| gain.is_finite() && *gain >= 0.0) {
            Err(format!("kp, ki and kd are {kp}, {ki} and {kd}: each must be 0 or more"))
        } else if !(tau.is_finite() && tau >= 0.0) {
            Err(format!("tau is {tau} s: it must be 0 or more"))
        } else if least.is_nan() || most.is_nan() || least > most {
            Err(format!("min is {} and max {}: min must be no more than max", shown(min), shown(max)))
        } else {
            Ok(())
        }
    }

    /// The least and the most, with no limit as an infinity.
    fn limits(&self) -> (f64, f64) {
        (self.min.unwrap_or(f64::NEG_INFINITY), self.max.unwrap_or(f64::INFINITY))
    }
}

/// A limit as someone would have typed it.
pub(crate) fn shown(limit: Option<f64>) -> String {
    limit.map_or_else(|| "none".into(), |limit| limit.to_string())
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
        self.last = None;
    }

    /// Whether it has a sample to go on from: it has stepped since it was made, reset or restarted.
    pub(crate) fn has_history(&self) -> bool {
        self.last.is_some()
    }

    /// The output for a measurement `dt` seconds after the last one, toward `target`.
    ///
    /// `rate`, if it is known, is how fast the measurement changes, and is used in place of the
    /// filtered derivative. The first sample of a history is neither differentiated nor
    /// integrated, and nor is one more than a second after the last: that starts the history
    /// again. A sample that cannot be used, or whose output would not be a number, is refused
    /// and changes nothing.
    pub fn step(&mut self, target: f64, measured: f64, rate: Option<f64>, dt: f64) -> Result<f64, String> {
        self.step_within(target, measured, rate, dt, f64::NEG_INFINITY, f64::INFINITY)
    }

    /// The same, with the output held this step within `least..=most` as well as the loop's own
    /// limits: for a loop whose output has something added to it before a limit, so that what
    /// it may give changes from step to step. Limits that leave nothing of the loop's own are
    /// refused, and change nothing.
    pub fn step_within(
        &mut self,
        target: f64,
        measured: f64,
        rate: Option<f64>,
        dt: f64,
        least: f64,
        most: f64,
    ) -> Result<f64, String> {
        let error = target - measured;
        if ![target, measured, error].iter().all(|value| value.is_finite()) || rate.is_some_and(|r| !r.is_finite()) {
            return Err(format!("target {target}, measurement {measured} and rate {rate:?}: each must be a number"));
        }
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("dt is {dt} s: it must be more than 0"));
        }
        let PidGains { kp, ki, kd, tau, .. } = self.gains;
        let (own_min, own_max) = self.gains.limits();
        let (min, max) = (own_min.max(least), own_max.min(most));
        if least.is_nan() || most.is_nan() || min > max {
            let (typed_min, typed_max) = (shown(self.gains.min), shown(self.gains.max));
            return Err(format!("{least} to {most} leaves nothing of the loop's own {typed_min} to {typed_max}"));
        }
        let last = self.last.filter(|_| dt <= 1.0);
        let derivative = match (rate, last) {
            (Some(rate), _) => rate,
            // The lag 1/(τs + 1) on the measurement's rate, which over the step is the difference
            // quotient, held: the lag answers a held input exactly. Its factor e^(−T/τ) is
            // between 0 and 1 for every τ and step, so it never rings, and τ = 0 makes it 0.
            (None, Some(last)) => {
                let kept = (-dt / tau).exp();
                kept * self.derivative + (1.0 - kept) * (measured - last.measured) / dt
            }
            (None, None) => 0.0,
        };
        let integral = match last {
            Some(last) => self.integral + dt / 2.0 * (error + last.error),
            None => self.integral,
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
