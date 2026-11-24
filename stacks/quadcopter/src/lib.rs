//! A physics world and a whole flight stack in one program.
//!
//! The program offers a quadcopter with its stack as one kind, `quadcopter_truth`: its body in
//! the world, its path planner, its path manager, its trajectory follower and its cascade
//! controller, wired together. Each one made is another quadcopter in the same world.
mod quadcopter;

pub use quadcopter::{BodySettings, Quadcopter};
