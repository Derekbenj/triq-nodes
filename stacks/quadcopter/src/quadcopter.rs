//! A quadcopter as one kind: its body and the nodes that fly it, the settings each is given,
//! and how they are wired.
//!
//! ```text
//! planner ─mission─▶ manager ─trajectory─▶ follower ─command─▶ cascade ─wrench─▶ body
//!                       ▲ estimate            ▲ estimate          ▲ estimate        │
//!                       └─────────────────────┴───────────────────┴──── state ◀─────┘
//! ```
use crate::POOL;
use triq::{Group, Placement};
use triq_algorithm_controllers::{CASCADE, CascadeSettings, FollowerSettings, TRAJECTORY_FOLLOWER};
use triq_algorithm_path_managers::{MANAGER, RouteSettings};
use triq_algorithm_path_planners::{PLANNER, PlannerSettings};
use triq_models::multirotor;
use triq_physics_rapier::MULTIROTOR;

/// A multirotor body's settings: where it starts, its timeout and mounts, and its model's own.
pub type BodySettings = triq_physics_rapier::Settings<multirotor::Settings>;

/// What the nodes of a quadcopter are called within it: those of one called `alpha` are
/// `alpha.body`, `alpha.planner` and so on.
pub const MEMBERS: [&str; 5] = ["body", "planner", "manager", "follower", "cascade"];

/// The most characters a quadcopter's name may have: triq's 32 for the whole name of a node,
/// less `.follower`, the end of its longest.
pub const LONGEST_NAME: usize = 23;

/// The settings a quadcopter's group gives each of its nodes. A node of a group takes what its
/// group gives it, not the settings of the request that made the group, so every quadcopter
/// starts with these, and a person changes them node by node.
///
/// The default is the reference quadcopter, standing on the ground at the world's origin, or
/// beside whatever stands there, with a planner that has no waypoints, so that it stands with its
/// rotors still until it is given a mission. Each node has its crate's own default, which fits the
/// others (see the README), but for the follower, which feeds forward the drag of its body's
/// rotors.
#[derive(Debug, Clone, PartialEq)]
pub struct Quadcopter {
    pub body: BodySettings,
    pub planner: PlannerSettings,
    pub manager: RouteSettings,
    pub follower: FollowerSettings,
    pub cascade: CascadeSettings,
}

impl Default for Quadcopter {
    fn default() -> Self {
        let body = BodySettings::default();
        // Fed nothing, the follower falls behind its trajectory by the drag over its position
        // loop's gain, 0.56 m on a leg of 5 m at the default limits, and its integral learns it.
        let follower = FollowerSettings { induced_drag: body.model.induced_drag, ..FollowerSettings::default() };
        Self {
            body,
            planner: PlannerSettings::default(),
            manager: RouteSettings::default(),
            follower,
            cascade: CascadeSettings::default(),
        }
    }
}

impl Quadcopter {
    /// A quadcopter whose stack hears how its body moves from the body itself: the truth.
    pub fn on_truth(&self) -> triq::Result<Group> {
        self.flown(Group::new(), "body/state")
    }

    /// `others`, with the body and the stack that flies it, which hears how the body moves on
    /// `estimate`: the body's own `state`, or an output of `others` that estimates it.
    fn flown(&self, others: Group, estimate: &str) -> triq::Result<Group> {
        // The body is the world's to run, on the program's own thread: its placement is not used.
        let pool = || Placement::pool(POOL);
        Ok(others
            .spawn(MULTIROTOR, "body", pool(), serde_json::to_value(&self.body)?)
            .spawn(PLANNER, "planner", pool(), serde_json::to_value(&self.planner)?)
            .spawn(MANAGER, "manager", pool(), serde_json::to_value(self.manager)?)
            .spawn(TRAJECTORY_FOLLOWER, "follower", pool(), serde_json::to_value(&self.follower)?)
            .spawn(CASCADE, "cascade", pool(), serde_json::to_value(&self.cascade)?)
            .connect("planner/mission", "manager/mission")
            .connect(estimate, "manager/estimate")
            .connect("manager/trajectory", "follower/trajectory")
            .connect(estimate, "follower/estimate")
            .connect("follower/command", "cascade/command")
            .connect(estimate, "cascade/estimate")
            .connect("cascade/wrench", "body/wrench"))
    }
}
