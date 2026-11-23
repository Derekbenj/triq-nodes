//! What can be wrong with a leg, and the checks every leg makes of what it is given.
use crate::Pose;

/// Why a leg cannot be made or sampled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A position, heading, speed, limit or time is not a finite number, or is too large to work with.
    NotFinite,
    /// A limit is zero or less, or a speed is less than zero.
    NotPositive,
    /// The leg would start faster, or accelerating harder, than its limits allow.
    StartBeyondLimits,
    /// A leg timed by its length has none: a linear leg needs one, and so does a quintic or
    /// trapezoidal leg that turns.
    NoLength,
    /// A linear leg was asked to start and end at rest.
    RestToRest,
    /// No duration was found over which the whole leg keeps its limits and passes its admission.
    NoDuration,
    /// It was sampled before it began, or after a linear leg ended.
    OutsideLeg,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Error::NotFinite => "a position, heading, speed, limit or time is not a finite number, or is too large",
            Error::NotPositive => "a limit is not more than zero, or a speed is less than zero",
            Error::StartBeyondLimits => "the leg would start faster, or accelerating harder, than its limits allow",
            Error::NoLength => "the leg has no length to be timed by, and a linear leg or a turn needs one",
            Error::RestToRest => "a linear leg cannot start and end at rest",
            Error::NoDuration => "no duration keeps the whole leg within its limits and passes its admission",
            Error::OutsideLeg => "sampled before the leg began, or after a linear leg ended",
        })
    }
}

impl std::error::Error for Error {}

/// Whether a leg from `start` to `finish` within `limits` can be worked out at all.
pub(crate) fn check(start: &Pose, finish: &Pose, limits: &[f64]) -> Result<(), Error> {
    if !start.is_finite() || !finish.is_finite() || limits.iter().any(|limit| !limit.is_finite()) {
        Err(Error::NotFinite)
    } else if limits.iter().any(|&limit| limit <= 0.0) {
        Err(Error::NotPositive)
    } else {
        Ok(())
    }
}

/// Whether a leg can be sampled `elapsed` seconds after it began.
pub(crate) fn check_time(elapsed: f64) -> Result<(), Error> {
    if !elapsed.is_finite() {
        Err(Error::NotFinite)
    } else if elapsed < 0.0 {
        Err(Error::OutsideLeg)
    } else {
        Ok(())
    }
}
