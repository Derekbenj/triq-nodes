//! How something moves, and how the places on it where sensors and cameras sit move with it.
use triq::prelude::*;

/// How a point on a body moves at one moment: where it is, how fast it goes and turns, which
/// way it faces, and what an accelerometer there would feel.
///
/// The world's axes are north, east and down. The point's own axes are front, right and down.
/// Lengths are metres, times seconds and angles radians.
///
/// Where it is, how fast it goes and which way it faces are of the moment `time`. How fast it
/// turns and what it feels are of the time that ended then: a world goes by steps, and a sensor
/// by readings, and each says what happened over its step or since its last reading, as a
/// mean. See `rates` and `specific_force`.
///
/// A body sends one as the truth about itself, and one for each of its mounts. An estimator
/// sends its estimate as one, measured from the same origin: its settings say where on the
/// earth the world's origin is. So whatever hears how a body moves can hear an estimate of it
/// instead, and the other way round. An estimator that has no estimate worth flying on yet
/// sends none.
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Motion")]
pub struct Motion {
    /// Seconds since the world it is in started. What is worked out from a motion is given the
    /// motion's time, and so the time between two of them is the time between two motions,
    /// however late either arrived.
    pub time: f64,
    /// Where it is from the world's origin, along the world's axes.
    pub position: [f64; 3],
    /// How fast it moves over the ground, along the world's axes.
    pub velocity: [f64; 3],
    /// Which way it faces: an x, y, z, w quaternion that turns its own axes into the world's.
    pub attitude: [f64; 4],
    /// How fast it turns, about its own axes: the mean over the step, or the time since the
    /// reading before, that ended at `time`. Turning at this for that long takes it from the way
    /// it faced then to the way it faces now.
    pub rates: [f64; 3],
    /// What an accelerometer feels, along its own axes: its acceleration less gravity's. At
    /// rest on the ground that is one g upward, `[0, 0, -9.81]`. In free fall it is zero. It is
    /// the mean over the step, or the time since the reading before, that ended at `time`, along
    /// the axes it had through that time: so over a step in which it turned, it is along the
    /// axes it had halfway through, and what it feels summed over the step is the change of its
    /// velocity less gravity's.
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

/// The most mounts a [`Mounts`] has room for.
pub const MOUNTS: usize = 8;

/// How each of a body's mounts moves.
///
/// A mount is a place on a body where sensors and cameras sit: where it is on the body, and
/// which way it faces there, are settings of the body. A sensor or a camera hears a body's
/// mounts and takes the one it was told to ride. Any number of them may ride the same mount.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Mounts")]
pub struct Mounts {
    /// How many of `mount` the body has.
    pub count: u32,
    pub mount: [Motion; MOUNTS],
}

impl Mounts {
    /// The mounts of a body, in order. One has room for [`MOUNTS`], and takes no more.
    pub fn new(mounts: &[Motion]) -> Self {
        let count = mounts.len().min(MOUNTS);
        let mut mount = [Motion::ORIGIN; MOUNTS];
        mount[..count].copy_from_slice(&mounts[..count]);
        Self { count: count as u32, mount }
    }

    /// How mount `index` moves; `None` if the body has no such mount.
    pub fn get(&self, index: u32) -> Option<&Motion> {
        self.mount.get(index as usize).filter(|_| index < self.count)
    }
}
