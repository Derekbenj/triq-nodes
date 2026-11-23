//! A mass that accelerates as it is told, and feels no gravity.
use crate::{Actuation, Blueprint, FRICTION, Freedom, Motion, Shape, Wrench, ball};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// A double integrator's settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// Kilograms.
    pub mass: f64,
    /// Metres: it is a solid ball this size.
    pub radius: f64,
}

impl Default for Settings {
    /// A ball of 1 kg, 20 cm across: chosen here.
    fn default() -> Self {
        Self { mass: 1.0, radius: 0.1 }
    }
}

/// What a double integrator is told: the acceleration to move with.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command {
    /// Metres per second squared, along the world's axes.
    pub linear: DVec3,
    /// Radians per second squared, about the body's own axes.
    pub angular: DVec3,
}

/// What a double integrator is, or why these settings cannot be one.
pub fn blueprint(settings: &Settings) -> Result<Blueprint, String> {
    Blueprint {
        mass: settings.mass,
        inertia: ball(settings.mass, settings.radius),
        shape: Shape::Ball { radius: settings.radius },
        friction: FRICTION,
        freedom: Freedom::Free,
        weightless: true,
    }
    .checked()
}

/// The force and torque that give the acceleration it is told, or none if it has heard
/// nothing lately. A command with a part that is not a number is no command.
pub fn drive(settings: &Settings, motion: &Motion, command: Option<&Command>) -> Actuation {
    let finite = |command: &&Command| command.linear.is_finite() && command.angular.is_finite();
    let Command { linear, angular } = command.filter(finite).copied().unwrap_or_default();
    Actuation::Wrench(Wrench {
        // The acceleration is along the world's axes, and the force along the body's.
        force: motion.attitude.inverse() * (settings.mass * linear),
        // A ball's inertia is the same about every axis, so ω × Iω is nothing and Iα is all
        // the torque that α takes.
        torque: ball(settings.mass, settings.radius) * angular,
    })
}
