//! A physics world and a whole flight stack in one program, which offers a quadcopter as one
//! kind.
//!
//! [`offer`] puts every kind of node the stack is made of on the program's runtime, the world's
//! bodies, the sensors, the estimator, the path planner, the path manager, the followers and the
//! controllers, and registers the quadcopters as groups of them:
//!
//! - `quadcopter_truth`, [`Quadcopter::on_truth`]: a multirotor body, a path planner, a path
//!   manager, a trajectory follower and a cascade controller, the three after the planner hearing
//!   how the body moves from the body itself.
//! - `quadcopter`, [`Quadcopter::on_estimate`]: the same, with an IMU, a satellite receiver, a
//!   barometer and a magnetometer on the body, and an estimator that hears them, which the three
//!   hear in the body's place.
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
mod answers;
mod quadcopter;

pub use answers::{ANSWERS, Answers, Awaited, PATIENCE};
pub use quadcopter::{BodySettings, Quadcopter, longest_name};

use triq::{Error, Runtime};
use triq_algorithm_sensors::ImuSettings;
use triq_physics_rapier::{Physics, WorldSettings};

/// The kind of a quadcopter that flies on its body's own state.
pub const QUADCOPTER_TRUTH: &str = "quadcopter_truth";

/// The kind of a quadcopter that flies on its own estimate.
pub const QUADCOPTER: &str = "quadcopter";

/// The pool the nodes of every quadcopter's stack run in.
pub const POOL: &str = "stack";

/// The threads of [`POOL`]: as many as a quadcopter on the truth has nodes that the runtime runs,
/// so that its planner, manager, follower and cascade each have a thread while there is one of
/// them, and as many as the sensors of one on its estimate, which read its body's mounts together;
/// more share the four, each node keeping one.
pub const THREADS: usize = 4;

/// A runtime called `name`, with the pool the quadcopters' stacks run in.
pub fn runtime(name: &str) -> triq::Result<Runtime> {
    Runtime::builder(name).pool(POOL, THREADS).start()
}

/// Offer, on `runtime`, a world of `world`'s settings with a body of every kind, every kind of
/// node of the sensors, estimators, planners, managers, followers and controllers, the
/// quadcopters, and the two kinds that say where to look from: a camera that follows a body, and
/// a body drawn where an estimate is. The runtime is the program's, and must have [`POOL`], as [`runtime`] makes it.
/// What comes back is the world: step it from the program's own loop, or with [`Physics::run`].
///
/// A quadcopter's IMU reads at the world's rate, so that its stack, which answers every estimate,
/// answers every step of the world, as the stack on the truth does.
pub fn offer(runtime: &Runtime, world: WorldSettings) -> triq::Result<Physics<'_>> {
    if !runtime.inventory().pools.iter().any(|pool| pool.name == POOL) {
        return Err(Error::Unknown(format!(
            "pool {POOL:?} in runtime {:?}, which a quadcopter's nodes run in: make the runtime with \
             triq_stack_quadcopter::runtime",
            runtime.name()
        )));
    }
    let rate_hz = world.rate_hz;
    let world = triq_physics_rapier::offer(runtime, world)?;
    triq_algorithm_sensors::offer(runtime)?;
    triq_algorithm_estimators::offer(runtime)?;
    triq_algorithm_path_planners::offer(runtime)?;
    triq_algorithm_path_managers::offer(runtime)?;
    triq_algorithm_controllers::offer(runtime)?;
    triq_algorithm_viewpoints::offer(runtime)?;
    let quadcopter = Quadcopter::default();
    runtime.register_group(QUADCOPTER_TRUTH, quadcopter.on_truth()?)?;
    let imu = ImuSettings { hz: rate_hz, ..quadcopter.imu };
    runtime.register_group(QUADCOPTER, Quadcopter { imu, ..quadcopter }.on_estimate()?)?;
    Ok(world)
}

/// Step `world`, which `runtime`'s is, until the runtime is asked to stop: on the wall clock at
/// the world's speed, or, `in_step`, as fast as every quadcopter answers ([`Answers`]). Either way
/// a world faster than the wall clock keeps the wall clock's pace for a while after something
/// was changed on the runtime ([`triq_physics_rapier::ATTENTION`]).
pub fn run(runtime: &Runtime, world: &mut Physics<'_>, in_step: bool) -> triq::Result {
    if !in_step {
        return world.run();
    }
    let mut answers = Answers::new(runtime)?;
    world.run_in_step(|time, waited| answers.answered(time, waited))
}
