//! How vehicles move, and the earth they move over, as plain arithmetic.
//!
//! A model is the settings of a vehicle, what it remembers from one step to the next, and a
//! function from how it moves now and what it is told to do to the force and torque on it. It
//! knows nothing of triq, and nothing of the physics engine that moves the body: a test flies
//! it with the free rigid body here, and a physics world flies it with its own.
//!
//! The world's axes are north, east and down. A body's own axes are front, right and down, and
//! their origin is its centre of mass. Lengths are metres, times seconds and angles radians.
pub mod double_integrator;
pub mod earth;
pub mod fixed_wing;
pub mod mount;
pub mod multirotor;
pub mod rigid;
pub mod single_integrator;
pub mod unicycle;

use glam::{DMat3, DQuat, DVec3};

/// How a body moves. Not the wire's `Motion`: this one is for arithmetic, and has no time.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Motion {
    /// From the world's origin, along the world's axes.
    pub position: DVec3,
    /// Along the world's axes.
    pub velocity: DVec3,
    /// Turns the body's axes into the world's.
    pub attitude: DQuat,
    /// About the body's own axes.
    pub rates: DVec3,
    /// Its acceleration less gravity's, along its own axes: what an accelerometer at its centre
    /// of mass reads.
    pub specific_force: DVec3,
}

/// A force and a torque on a body, along and about its own axes, through its centre of mass.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Wrench {
    pub force: DVec3,
    pub torque: DVec3,
}

/// What a model asks of whatever moves the body, for one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Actuation {
    /// Push and turn it with this.
    Wrench(Wrench),
    /// Move it at this, whatever forces say: `linear` along the world's axes, `angular` about
    /// the body's own.
    Velocity { linear: DVec3, angular: DVec3 },
}

/// What a body is, for whatever moves it. Plain data.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blueprint {
    /// Kilograms.
    pub mass: f64,
    /// About the centre of mass, along the body's axes, in kilogram square metres.
    pub inertia: DMat3,
    /// What it collides as.
    pub shape: Shape,
    /// Its coefficient of friction with whatever it touches.
    pub friction: f64,
    pub freedom: Freedom,
    /// Gravity does not pull on it.
    pub weightless: bool,
}

/// What a body collides as, centred on its centre of mass and along its own axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    Ball {
        radius: f64,
    },
    /// Half its length, width and height.
    Box {
        half: DVec3,
    },
    /// Along its front: a cylinder `2 · half_length` long with a half ball at each end.
    Capsule {
        half_length: f64,
        radius: f64,
    },
}

/// How a body may move.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Freedom {
    /// It moves and turns as forces say.
    Free,
    /// It is held to the ground plane: it does not move along down, roll or pitch.
    Planar,
    /// Its velocity is imposed: it is not moved by forces at all.
    Imposed,
}

impl Blueprint {
    /// Why this cannot be a body, if it cannot.
    pub fn check(&self) -> Result<(), String> {
        positive("mass", self.mass)?;
        match self.shape {
            Shape::Ball { radius } => positive("a ball's radius", radius)?,
            Shape::Box { half } => {
                for (name, value) in ["half length", "half width", "half height"].into_iter().zip(half.to_array()) {
                    positive(&format!("a box's {name}"), value)?;
                }
            }
            Shape::Capsule { half_length, radius } => {
                not_negative("a capsule's half length", half_length)?;
                positive("a capsule's radius", radius)?;
            }
        }
        let inertia = self.inertia;
        if !inertia.is_finite() || inertia != inertia.transpose() {
            return Err(format!("the inertia {inertia} must be finite and symmetric"));
        }
        // Sylvester's criterion: a symmetric matrix is positive definite when its leading
        // minors are all positive. Then every turn of the body takes energy.
        let [x, y, _] = inertia.to_cols_array_2d();
        let minors = [x[0], x[0] * y[1] - x[1] * y[0], inertia.determinant()];
        if minors.iter().any(|minor| *minor <= 0.0) {
            return Err(format!("the inertia {inertia} must be positive definite"));
        }
        not_negative("friction", self.friction)
    }

    /// This, if it can be a body.
    pub(crate) fn checked(self) -> Result<Self, String> {
        self.check().map(|()| self)
    }
}

/// A middling coefficient of friction, chosen here, for a body whose model says nothing of it.
pub(crate) const FRICTION: f64 = 0.5;

/// A solid ball's inertia: 2/5 m r² about every axis.
pub(crate) fn ball(mass: f64, radius: f64) -> DMat3 {
    DMat3::from_diagonal(DVec3::splat(0.4 * mass * radius * radius))
}

/// Why `value` cannot be `name`, if it is not a number more than 0.
pub(crate) fn positive(name: &str, value: f64) -> Result<(), String> {
    if value > 0.0 && value.is_finite() { Ok(()) } else { Err(format!("{name} is {value}: it must be more than 0")) }
}

/// Why `value` cannot be `name`, if it is not a number of 0 or more.
pub(crate) fn not_negative(name: &str, value: f64) -> Result<(), String> {
    if value >= 0.0 && value.is_finite() { Ok(()) } else { Err(format!("{name} is {value}: it must be 0 or more")) }
}
