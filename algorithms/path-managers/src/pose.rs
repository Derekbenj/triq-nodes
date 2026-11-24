//! Where a leg starts and ends, the short way to a heading, and the way from one pose to the next.
//!
//! Positions are metres north, east and down. A yaw is radians, positive to the right seen from
//! above. A leg does not wrap its yaw: it runs on past a half turn, so that it never jumps.
use crate::Error;
use glam::DVec3;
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

/// A difference no more than this times the larger of two numbers is between 4 and 8 of the
/// smallest steps that numbers so large can take, as one such step is between half and all of
/// `f64::EPSILON` times the number: a difference their rounding can make.
const RESOLUTION: f64 = 4.0 * f64::EPSILON;

/// A length, turn or rate no more than this, in metres, radians and seconds, is too small to time:
/// a trillionth, far below what a vehicle can tell, and large enough that the times worked out
/// from it under any limits a vehicle has are ordinary numbers.
const NEGLIGIBLE: f64 = 1e-12;

/// Whether `size` is too small to be anything: no more than [`NEGLIGIBLE`], or no more than its
/// numbers' rounding where they are as large as `scale`.
pub(crate) fn is_negligible(size: f64, scale: f64) -> bool {
    size <= NEGLIGIBLE.max(RESOLUTION * scale)
}

/// The way from one pose to another that a leg from rest to rest goes: along the straight line
/// between them, and round the short way from one heading to the other.
///
/// Such a leg goes a fraction s of the way along its line and round its turn at once. It goes at
/// a speed s' L and turns at a rate s' |turn|, so it keeps a speed limit v and a yaw rate limit ω
/// while s' ≤ min(v / L, ω / |turn|), and its accelerations likewise: whichever of the line and the
/// turn is the tighter holds it back, and a way with no length is a turn where it stands.
///
/// A line too short to hold or to time is no line: one its positions cannot tell apart has no
/// positions along it, and one of no more than a trillionth of a metre takes no time worth
/// timing. A leg along it stays at its start and is at its finish when it ends. A turn likewise
/// is no turn, which is what rounding leaves of whole turns.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Way {
    start: Pose,
    /// Where it ends, its yaw the short way round from the start's, or the start's if it has no turn.
    pub(crate) finish: Pose,
    line: DVec3,
    /// Metres, or zero for no line.
    pub(crate) length: f64,
    /// Radians, the short way round, or zero for no turn.
    pub(crate) turn: f64,
}

impl Way {
    pub(crate) fn new(start: Pose, finish: Pose) -> Result<Self, Error> {
        if !start.is_finite() || !finish.is_finite() {
            return Err(Error::NotFinite);
        }
        let line = DVec3::from(finish.position) - DVec3::from(start.position);
        let length = line.length();
        if !length.is_finite() {
            return Err(Error::NotFinite);
        }
        let farthest = start.position.iter().chain(&finish.position).fold(0.0, |far: f64, value| far.max(value.abs()));
        let length = if is_negligible(length, farthest) { 0.0 } else { length };
        let heading = nearest_heading(start.yaw, finish.yaw)?;
        let (turn, heading) = match heading - start.yaw {
            turn if is_negligible(turn.abs(), start.yaw.abs().max(finish.yaw.abs())) => (0.0, start.yaw),
            turn => (turn, heading),
        };
        Ok(Self { start, finish: Pose { yaw: heading, ..finish }, line, length, turn })
    }

    /// Whether it has neither a line nor a turn.
    pub(crate) fn is_nowhere(&self) -> bool {
        self.length == 0.0 && self.turn == 0.0
    }

    /// The largest a rate of the fraction of the way may be, so that the same rate of its line is
    /// no more than `along` and of its turn no more than `round`; infinite if it has neither.
    pub(crate) fn rate_limit(&self, along: f64, round: f64) -> f64 {
        (along / self.length).min(round / self.turn.abs())
    }

    /// Where it is a fraction `s` of the way along, given the fraction and its rates of change
    /// with time: velocity and yaw rate from the first, acceleration and yaw acceleration from the
    /// second, and jerk and snap from the third and fourth.
    pub(crate) fn at(&self, [s, rate, change, jerk, snap]: [f64; 5]) -> Trajectory {
        let line = if self.length > 0.0 { self.line } else { DVec3::ZERO };
        Trajectory {
            time: 0.0,
            position: (DVec3::from(self.start.position) + line * s).to_array(),
            velocity: (line * rate).to_array(),
            acceleration: (line * change).to_array(),
            jerk: (line * jerk).to_array(),
            snap: (line * snap).to_array(),
            yaw: self.start.yaw + self.turn * s,
            yaw_rate: self.turn * rate,
            yaw_acceleration: self.turn * change,
            landed: false,
        }
    }
}
