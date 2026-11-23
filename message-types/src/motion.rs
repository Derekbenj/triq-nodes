//! How something moves.
use triq::prelude::*;

/// How a point on a body moves at one moment: where it is, how fast it goes and turns, which
/// way it faces, and what an accelerometer there would feel.
///
/// The world's axes are north, east and down. The point's own axes are front, right and down.
/// Lengths are metres, times seconds and angles radians.
///
/// A body sends one as the truth about itself, and one for each of its mounts. An estimator
/// sends its estimate as one. So whatever hears how a body moves can hear an estimate of it
/// instead, and the other way round.
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Motion")]
pub struct Motion {
    /// Seconds since the world it is in started. What is worked out from a motion is given the
    /// motion's time, and so the time between two of them is the time between two motions,
    /// however late either arrived.
    pub time: f64,
    /// Where it is, along the world's axes.
    pub position: [f64; 3],
    /// How fast it moves over the ground, along the world's axes.
    pub velocity: [f64; 3],
    /// Which way it faces: an x, y, z, w quaternion that turns its own axes into the world's.
    pub attitude: [f64; 4],
    /// How fast it turns, about its own axes.
    pub rates: [f64; 3],
    /// What an accelerometer feels, along its own axes: its acceleration less gravity's. At
    /// rest on the ground that is one g upward, `[0, 0, -9.81]`. In free fall it is zero.
    pub specific_force: [f64; 3],
}

impl Motion {
    /// At the world's origin, level, facing north and still.
    pub const ORIGIN: Self = Self {
        time: 0.0,
        position: [0.0; 3],
        velocity: [0.0; 3],
        attitude: [0.0, 0.0, 0.0, 1.0],
        rates: [0.0; 3],
        specific_force: [0.0; 3],
    };
}

impl Default for Motion {
    fn default() -> Self {
        Self::ORIGIN
    }
}
