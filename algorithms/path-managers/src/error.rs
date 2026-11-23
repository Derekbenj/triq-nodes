//! What can be wrong with a leg, and the checks every leg makes of what it is given.

/// Why a leg cannot be made or sampled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A position, heading, turn, limit or time is not a finite number, or is too large to work with.
    NotFinite,
    /// A limit is zero or less.
    NotPositive,
    /// A brake was asked to start faster, or accelerating harder, than its limits allow.
    StartBeyondLimits,
    /// No duration was found over which the whole leg keeps its limits and passes its admission.
    NoDuration,
    /// It was sampled before it began.
    OutsideLeg,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Error::NotFinite => "a position, heading, turn, limit or time is not a finite number, or is too large",
            Error::NotPositive => "a limit is not more than zero",
            Error::StartBeyondLimits => "a brake would start faster, or accelerating harder, than its limits allow",
            Error::NoDuration => "no duration keeps the whole leg within its limits and passes its admission",
            Error::OutsideLeg => "sampled before the leg began",
        })
    }
}

impl std::error::Error for Error {}

/// Whether every limit is a finite number more than zero.
pub(crate) fn check_limits(limits: &[f64]) -> Result<(), Error> {
    if limits.iter().any(|limit| !limit.is_finite()) {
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
