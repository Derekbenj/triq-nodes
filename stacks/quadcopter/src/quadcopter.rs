//! A quadcopter: its body and the nodes that fly it, and the settings each is given.
use triq_algorithm_controllers::{CascadeSettings, FollowerSettings};
use triq_algorithm_path_managers::RouteSettings;
use triq_algorithm_path_planners::PlannerSettings;
use triq_models::multirotor;

/// A multirotor body's settings: where it starts, its timeout and mounts, and its model's own.
pub type BodySettings = triq_physics_rapier::Settings<multirotor::Settings>;

/// The settings a quadcopter's group gives each of its nodes. A node of a group takes what its
/// group gives it, not the settings of the request that made the group, so every quadcopter
/// starts with these, and a person changes them node by node.
///
/// The default is each crate's own default, every one of which fits the others (see the
/// README): the reference quadcopter, standing on the ground at the world's origin, or beside
/// whatever stands there, with a planner that has no waypoints, so that it stands with its rotors
/// still until it is given a mission.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Quadcopter {
    pub body: BodySettings,
    pub planner: PlannerSettings,
    pub manager: RouteSettings,
    pub follower: FollowerSettings,
    pub cascade: CascadeSettings,
}
