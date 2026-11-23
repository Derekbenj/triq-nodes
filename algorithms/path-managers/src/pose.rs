//! Where a leg starts and ends, and the short way to a heading.
//!
//! Positions are metres north, east and down. A yaw is radians, positive to the right seen from
//! above. A leg does not wrap its yaw: it runs on past a half turn, so that it never jumps.
use crate::Error;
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
/// way from `from` ends. Within half a turn of `from`, that is `heading` itself. A turn that is
/// not a finite number, as between two headings near the largest there are, is `NotFinite`.
pub fn nearest_heading(from: f64, heading: f64) -> Result<f64, Error> {
    let turn = heading - from;
    if !turn.is_finite() {
        return Err(Error::NotFinite);
    }
    if turn.abs() <= PI {
        return Ok(heading);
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
    Ok(from + shortest)
}
