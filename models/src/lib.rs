//! How vehicles move, and the earth they move over, as plain arithmetic.
//!
//! A model is the settings of a vehicle, what it remembers from one step to the next, and a
//! function from how it moves now and what it is told to do to the force and torque on it. It
//! knows nothing of triq, and nothing of the physics engine that moves the body: a test flies
//! it with the free rigid body here, and a physics world flies it with its own.
//!
//! The world's axes are north, east and down. A body's own axes are front, right and down, and
//! their origin is its centre of mass. Lengths are metres, times seconds and angles radians.
pub mod earth;
