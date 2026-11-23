//! Where a leg starts and ends, the short way to a heading, and what can be wrong with a leg.
//!
//! Positions are metres north, east and down. A yaw is radians, positive to the right seen from
//! above. A leg does not wrap its yaw: it runs on past a half turn, so that it never jumps.
use std::f64::consts::{PI, TAU};
use triq_message_types::Trajectory;

/// A place, and which way to face there.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Pose {
    /// Metres north, east and down from the world's origin.
    pub position: [f64; 3],
    /// Radians, positive to the right seen from above. Headings a whole turn apart are the same.
    pub yaw: f64,
}

impl Pose {
    pub(crate) fn is_finite(&self) -> bool {
        self.position.iter().all(|value| value.is_finite()) && self.yaw.is_finite()
    }

    /// Here, and still.
    pub(crate) fn at_rest(&self) -> Trajectory {
        Trajectory { position: self.position, yaw: self.yaw, ..Trajectory::default() }
    }
}

/// `heading`, give or take whole turns, as near to `from` as it can be: where a turn the short
/// way from `from` ends. Within half a turn of `from`, that is `heading` itself.
pub fn nearest_heading(from: f64, heading: f64) -> f64 {
    let turn = heading - from;
    if turn.abs() <= PI {
        return heading;
    }
    // The remainder is exact, so a whole number of turns comes back as no turn at all.
    let turn = turn % TAU;
    let shortest = if turn > PI {
        turn - TAU
    } else if turn < -PI {
        turn + TAU
    } else {
        turn
    };
    from + shortest
}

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
