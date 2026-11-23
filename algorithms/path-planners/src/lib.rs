//! Path planners, as triq nodes.
//!
//! A path planner holds the mission a vehicle is to fly, and sends it to whatever flies it.
//!
//! [`offer`] puts this crate's kind of node on a program's runtime:
//!
//! - `path_planner`, [`PlannerNode`]: hears nothing, sends `mission`. Its settings are the
//!   mission, and [`Plan`] is the plain struct that keeps it and counts its revisions.
//!
//! | File | What it is |
//! | --- | --- |
//! | `plan.rs` | [`Plan`], [`PlannerSettings`], [`WaypointSettings`]: a mission typed as settings |
//! | `plan/node.rs` | [`PlannerNode`], [`PlannerPorts`]: the plan as a node |
mod plan;

pub use plan::{MOST_WAYPOINTS, Plan, PlannerNode, PlannerPorts, PlannerSettings, WaypointSettings};

/// The kind of node a [`Plan`] is.
pub const PLANNER: &str = "path_planner";

/// Offer this crate's kind of node on `runtime`. The runtime runs each on the thread it is
/// placed on: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<PlannerNode>(PLANNER)
}
