//! A body that moves at the velocity it is told, whatever forces say.
use crate::{Actuation, Blueprint, FRICTION, Freedom, Shape, ball};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// A single integrator's settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// Metres: it collides as a ball this size.
    pub radius: f64,
}

impl Default for Settings {
    /// A ball 20 cm across: a size chosen here.
    fn default() -> Self {
        Self { radius: 0.1 }
    }
}

/// What a single integrator is told: the velocity to move at.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command {
    /// Metres per second, along the world's axes.
    pub linear: DVec3,
    /// Radians per second, about the body's own axes.
    pub angular: DVec3,
}

/// What a single integrator is, or why these settings cannot be one.
pub fn blueprint(settings: &Settings) -> Result<Blueprint, String> {
    // Nothing pushes a body whose velocity is imposed: the mass and inertia of a 1 kg ball are
    // only what every blueprint has.
    let mass = 1.0;
    Blueprint {
        mass,
        inertia: ball(mass, settings.radius),
        shape: Shape::Ball { radius: settings.radius },
        friction: FRICTION,
        freedom: Freedom::Imposed,
        weightless: true,
    }
    .checked()
}

/// The velocity it is told, or standing still if it has heard nothing lately. A command with a
/// part that is not a number is no command.
pub fn drive(command: Option<&Command>) -> Actuation {
    let finite = |command: &&Command| command.linear.is_finite() && command.angular.is_finite();
    let Command { linear, angular } = command.filter(finite).copied().unwrap_or_default();
    Actuation::Velocity { linear, angular }
}
