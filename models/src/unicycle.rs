//! A body held to the ground and driven by the forces of its tyres alone, which it works out at
//! its centre of mass: forward toward its speed, sideways to keep going where it points, and a
//! torque toward its turn rate. Each tyre force holds only as much as its grip; past that, it
//! slides. Its turn is held to no grip: told to turn faster than its tyres can corner, it turns
//! anyway, slides, and with both tyre forces at their limits drifts rather than settling.
use crate::{Actuation, Blueprint, Freedom, Motion, Shape, Wrench, positive};
use glam::{DMat3, DVec3};
use serde::{Deserialize, Serialize};

/// A unicycle's settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// Kilograms.
    pub mass: f64,
    /// Kilogram square metres, about down.
    pub yaw_inertia: f64,
    /// Metres per second squared: the most its tyres push it forward or back. Asked for more,
    /// they spin or lock.
    pub grip_forward: f64,
    /// Metres per second squared: the most its tyres push it sideways. Asked for more, it slides.
    pub grip_sideways: f64,
    /// Seconds: the time constant with which its speed closes on the speed it is told.
    pub speed_time: f64,
    /// Seconds: the time constant with which its turn closes on the turn rate it is told.
    pub turn_time: f64,
    /// Its length, width and height in metres: it collides as a box this size.
    pub size: [f64; 3],
}

impl Default for Settings {
    /// A small wheeled robot, made up here: nothing in the reference drives on wheels.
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

/// The force of its tyres and the torque that turns it, held over a step of `dt`, or what brakes
/// it and stops its turning if it has heard nothing lately. A command with a part that is not a
/// number is no command.
pub fn drive(settings: &Settings, motion: &Motion, command: Option<&Command>, dt: f64) -> Actuation {
    let finite = |command: &&Command| command.speed.is_finite() && command.turn_rate.is_finite();
    let Command { speed, turn_rate } = command.filter(finite).copied().unwrap_or_default();
    let mass = settings.mass;
    let own = motion.attitude.inverse() * motion.velocity;
    let (forward, sideways, yaw_rate) = (own.x, own.y, motion.rates.z);
    // Along its own axes, m (v̇ + r u) is the sideways force. With v̇ = -v / dt it takes out
    // the sideways speed in one step, and r u is what keeps it going where it points. A step of
    // no time takes out nothing.
    let slip = if dt > 0.0 { sideways / dt } else { 0.0 };
    Actuation::Wrench(Wrench {
        force: DVec3::new(
            within(mass * (speed - forward) * closing(dt, settings.speed_time), mass * settings.grip_forward),
            within(mass * (yaw_rate * forward - slip), mass * settings.grip_sideways),
            0.0,
        ),
        torque: DVec3::new(0.0, 0.0, settings.yaw_inertia * (turn_rate - yaw_rate) * closing(dt, settings.turn_time)),
    })
}

/// How much of a gap to close in a second, held over a step of `dt`, for a first-order lag with
/// `time_constant` to close as it would: (1 − e^(−dt/τ)) / dt.
///
/// A speed x told x* follows ẋ = (x* − x) / τ, which after a step leaves x* − x times e^(−dt/τ)
/// of the gap. A push held over the step moves x by its rate times dt, so a rate of
/// (x* − x)(1 − e^(−dt/τ)) / dt lands it there whatever τ is, without overshoot. As dt / τ goes
/// to 0 this is 1/τ, which a step of no time, or less, is given.
fn closing(dt: f64, time_constant: f64) -> f64 {
    if dt > 0.0 { (1.0 - (-dt / time_constant).exp()) / dt } else { 1.0 / time_constant }
}

/// `value`, held to no more than `limit` either way.
fn within(value: f64, limit: f64) -> f64 {
    // Not `clamp`, which would panic on settings that `blueprint` refuses.
    value.max(-limit).min(limit)
}
