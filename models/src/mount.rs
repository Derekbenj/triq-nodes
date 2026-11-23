//! How a place fixed to a body, where a sensor or a camera sits, moves with the body.
use crate::Motion;
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// A place fixed to a body, and which way it faces there: a setting of the body.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Mount {
    /// From the body's centre of mass, along its axes.
    pub position: [f64; 3],
    /// Radians. The mount's axes are the body's turned by `yaw` about down, then by `pitch`
    /// about the right that leaves, then by `roll` about the front that leaves.
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

impl Mount {
    /// Turns the mount's axes into the body's.
    pub fn attitude(&self) -> DQuat {
        DQuat::from_rotation_z(self.yaw) * DQuat::from_rotation_y(self.pitch) * DQuat::from_rotation_x(self.roll)
    }
}

/// How `mount` moves on a body that moves as `body` does and spins up at
/// `angular_acceleration`, about its own axes. The rates and specific force are along the
/// mount's axes.
pub fn at(mount: &Mount, body: &Motion, angular_acceleration: DVec3) -> Motion {
    let (place, turn, rates) = (DVec3::from_array(mount.position), mount.attitude(), body.rates);
    // A point fixed to the body at r goes at v + R(ω × r), and accelerates at
    // p̈ + R(α × r + ω × (ω × r)). Less gravity, and along the body's axes, the first term is
    // what the body's own accelerometer feels.
    let swing = angular_acceleration.cross(place) + rates.cross(rates.cross(place));
    Motion {
        position: body.position + body.attitude * place,
        velocity: body.velocity + body.attitude * rates.cross(place),
        attitude: body.attitude * turn,
        rates: turn.inverse() * rates,
        specific_force: turn.inverse() * (body.specific_force + swing),
    }
}
