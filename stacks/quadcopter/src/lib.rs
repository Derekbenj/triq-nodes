//! A physics world and a whole flight stack in one program, which offers a quadcopter as one
//! kind.
//!
//! [`offer`] puts every kind of node the stack is made of on the program's runtime, the world's
//! bodies, the path planner, the path manager, the followers and the controllers, and registers
//! the quadcopters as groups of them:
//!
//! - `quadcopter_truth`, [`Quadcopter::on_truth`]: a multirotor body, a path planner, a path
//!   manager, a trajectory follower and a cascade controller, the three after the planner hearing
//!   how the body moves from the body itself.
//!
//! Each one made is another quadcopter, with its own stack, in the same world. The stacks' nodes
//! share the threads of one pool of the runtime, [`POOL`], which [`runtime`] makes; the world
//! steps on the program's own thread.
//!
//! ```no_run
//! # fn main() -> triq::Result {
//! let runtime = triq_stack_quadcopter::runtime("quadcopter")?;
//! let mut world = triq_stack_quadcopter::offer(&runtime, Default::default())?;
//! world.run() // steps on the wall clock until the runtime is asked to stop
//! # }
//! ```
mod quadcopter;

pub use quadcopter::{BodySettings, LONGEST_NAME, MEMBERS, Quadcopter};

use triq::{Error, Runtime};
use triq_physics_rapier::{Physics, WorldSettings};

/// The kind of a quadcopter that flies on its body's own state.
pub const QUADCOPTER_TRUTH: &str = "quadcopter_truth";

/// The pool the nodes of every quadcopter's stack run in.
pub const POOL: &str = "stack";

/// The threads of [`POOL`]: as many as a quadcopter has nodes that the runtime runs, so that a
/// quadcopter's planner, manager, follower and cascade each have a thread while there is one of
/// them; more quadcopters share the four, each node keeping one.
pub const THREADS: usize = 4;

/// A runtime called `name`, with the pool the quadcopters' stacks run in.
pub fn runtime(name: &str) -> triq::Result<Runtime> {
    Runtime::builder(name).pool(POOL, THREADS).start()
}

/// Offer, on `runtime`, a world of `world`'s settings with a body of every kind, every kind of
/// node of the planners, managers, followers and controllers, and the quadcopters. The runtime
/// is the program's, and must have [`POOL`], as [`runtime`] makes it. What comes back is the
/// world: step it from the program's own loop, or with [`Physics::run`].
pub fn offer(runtime: &Runtime, world: WorldSettings) -> triq::Result<Physics<'_>> {
    if !runtime.inventory().pools.iter().any(|pool| pool.name == POOL) {
        return Err(Error::Unknown(format!(
            "pool {POOL:?} in runtime {:?}, which a quadcopter's nodes run in: make the runtime with \
             triq_stack_quadcopter::runtime",
            runtime.name()
        )));
    }
    let world = triq_physics_rapier::offer(runtime, world)?;
    triq_algorithm_path_planners::offer(runtime)?;
    triq_algorithm_path_managers::offer(runtime)?;
    triq_algorithm_controllers::offer(runtime)?;
    runtime.register_group(QUADCOPTER_TRUTH, Quadcopter::default().on_truth()?)?;
    Ok(world)
}
