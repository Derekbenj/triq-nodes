//! A body held to the ground and driven by the forces of its tyres alone, which it works out at
//! its centre of mass: forward toward its speed, sideways to keep going where it points, and a
//! torque toward its turn rate. Each tyre force holds only as much as its grip; past that, it
//! slides.
use crate::{Actuation, Blueprint, Freedom, Motion, Shape, Wrench, positive};
use glam::{DMat3, DVec3};
use serde::{Deserialize, Serialize};

/// A unicycle's settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// Kilograms.
    pub mass: f64,
    /// Kilogram square metres, about down.
    pub yaw_inertia: f64,
    /// The most its tyres push it forward or back, and sideways, in metres per second squared:
    /// more than that and they slip.
    pub grip_forward: f64,
    pub grip_sideways: f64,
    /// Seconds: it closes on its speed, and on its turn rate, at the difference over these.
    pub speed_time: f64,
    pub turn_time: f64,
    /// Its length, width and height in metres: it collides as a box this size.
    pub size: [f64; 3],
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            mass: 10.0,
            // A 10 kg box 0.6 m by 0.4 m: m (l² + w²) / 12.
            yaw_inertia: 0.43,
            grip_forward: 4.0,
            grip_sideways: 6.0,
            speed_time: 0.5,
            turn_time: 0.25,
            size: [0.6, 0.4, 0.3],
        }
    }
}

/// What a unicycle is told: how fast to drive and to turn.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command {
    /// Metres per second, forward.
    pub speed: f64,
    /// Radians per second about down: positive turns to the right.
    pub turn_rate: f64,
}

/// What a unicycle is, or why these settings cannot be one.
pub fn blueprint(settings: &Settings) -> Result<Blueprint, String> {
    positive("yaw_inertia", settings.yaw_inertia)?;
    positive("grip_forward", settings.grip_forward)?;
    positive("grip_sideways", settings.grip_sideways)?;
    positive("speed_time", settings.speed_time)?;
    positive("turn_time", settings.turn_time)?;
    Blueprint {
        mass: settings.mass,
        // It cannot roll or pitch, so only the inertia about down matters. The same about the
        // other two keeps the matrix positive definite.
        inertia: DMat3::from_diagonal(DVec3::splat(settings.yaw_inertia)),
        shape: Shape::Box { half: DVec3::from_array(settings.size) / 2.0 },
        // The tyre forces are the model's: the collider adds none of its own.
        friction: 0.0,
        freedom: Freedom::Planar,
        weightless: false,
    }
    .checked()
}

/// The force of its tyres and the torque that turns it, for a step of `dt`, or what brakes it
/// and stops its turning if it has heard nothing lately.
pub fn drive(settings: &Settings, motion: &Motion, command: Option<&Command>, dt: f64) -> Actuation {
    let Command { speed, turn_rate } = command.copied().unwrap_or_default();
    let mass = settings.mass;
    let own = motion.attitude.inverse() * motion.velocity;
    let (forward, sideways, yaw_rate) = (own.x, own.y, motion.rates.z);
    // Along its own axes, m (v̇ + r u) is the sideways force. With v̇ = -v / dt it takes out
    // the sideways speed in one step, and r u is what keeps it going where it points. A step of
    // no time takes out nothing.
    let slip = if dt > 0.0 { sideways / dt } else { 0.0 };
    Actuation::Wrench(Wrench {
        force: DVec3::new(
            within(mass * (speed - forward) / settings.speed_time, mass * settings.grip_forward),
            within(mass * (yaw_rate * forward - slip), mass * settings.grip_sideways),
            0.0,
        ),
        torque: DVec3::new(0.0, 0.0, settings.yaw_inertia * (turn_rate - yaw_rate) / settings.turn_time),
    })
}

/// `value`, held to no more than `limit` either way.
fn within(value: f64, limit: f64) -> f64 {
    // Not `clamp`, which would panic on settings that `blueprint` refuses.
    value.max(-limit).min(limit)
}
