//! What can be wrong with a leg, and the checks every leg makes of what it is given.

/// Why a leg cannot be made or sampled.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Error {
    /// A position, heading, turn or time is not a finite number, or is too large to work with.
    NotFinite,
    /// A limit that is not a finite number more than zero: its name as it is typed, and its value.
    Limit { name: &'static str, value: f64 },
    /// A brake was asked to start faster, or accelerating harder, than its limits allow.
    StartBeyondLimits,
    /// No duration was found that the leg's admission test passes.
    NoDuration,
    /// It was sampled before it began.
    OutsideLeg,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::NotFinite => {
                f.write_str("a position, heading, turn or time is not a finite number, or is too large")
            }
            Error::Limit { name, value } => write!(f, "{name} is {value}: it must be a number more than zero"),
            Error::StartBeyondLimits => {
                f.write_str("a brake would start faster, or accelerating harder, than its limits allow")
            }
            Error::NoDuration => f.write_str("no duration passes the leg's admission test"),
            Error::OutsideLeg => f.write_str("sampled before the leg began"),
        }
    }
}

impl std::error::Error for Error {}

/// Whether each limit, by its name as it is typed, is a finite number more than zero.
pub(crate) fn check_limits(limits: &[(&'static str, f64)]) -> Result<(), Error> {
    match limits.iter().find(|(_, value)| !(value.is_finite() && *value > 0.0)) {
        Some(&(name, value)) => Err(Error::Limit { name, value }),
        None => Ok(()),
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
