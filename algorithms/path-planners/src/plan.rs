//! A mission typed as settings: the waypoints a vehicle is to fly, in order, and whether it goes
//! round again after the last.
mod node;

pub use node::{PlannerNode, PlannerPorts};

use serde::{Deserialize, Serialize};
use triq_message_types::{Mission, Waypoint};

/// The most waypoints a mission may have: a choice. triq declares no most for a list, and
/// delivered 4096 when its review tried: a list output starts with room for 1024 and grows by powers of two
/// when a longer one is sent, and growing makes new shared memory that each listener must open. A
/// mission longer than this is refused, so that the output never grows.
pub const MOST_WAYPOINTS: usize = 1024;

/// A planner's settings, which are its mission.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PlannerSettings {
    /// Where to fly, in order. With none, there is no mission to send.
    pub waypoints: Vec<WaypointSettings>,
    /// After the last waypoint, go to the first again.
    pub repeat: bool,
}

/// One place of a mission, as it is typed: see [`Waypoint`] for what each is.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WaypointSettings {
    /// Metres north, east and down from the world's origin.
    pub position: [f64; 3],
    /// Radians, positive to the right seen from above.
    pub yaw: f64,
    /// Metres per second.
    pub speed: f64,
    /// Seconds.
    pub hold_seconds: f64,
    pub hold_forever: bool,
}

impl Default for WaypointSettings {
    /// Facing north, at flightstack's 3 m/s for the waypoints it loads (`RouteConfig`), not
    /// holding: so that a short mission is typed as its places alone. A place not typed is 2 m
    /// over the origin, a path manager's own takeoff height: the ground is no place to fly to.
    fn default() -> Self {
        Self { position: [0.0, 0.0, -2.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false }
    }
}

/// The mission a planner sends, and its revision, which counts the changes to its settings.
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    waypoints: Vec<Waypoint>,
    mission: Mission,
}

impl Plan {
    /// The mission of `settings`, as revision 0.
    pub fn new(settings: &PlannerSettings) -> Result<Self, String> {
        let waypoints = waypoints(settings)?;
        Ok(Self { waypoints, mission: Mission { revision: 0, repeat: settings.repeat } })
    }

    /// New settings: if they change the mission, it is the next revision. Refused, they change
    /// nothing.
    pub fn set(&mut self, settings: &PlannerSettings) -> Result<(), String> {
        let waypoints = waypoints(settings)?;
        if waypoints != self.waypoints || settings.repeat != self.mission.repeat {
            let revision = self.mission.revision.wrapping_add(1);
            *self = Self { waypoints, mission: Mission { revision, repeat: settings.repeat } };
        }
        Ok(())
    }

    /// The waypoints to send, and what is beside them; none while it has no waypoints.
    pub fn mission(&self) -> Option<(&[Waypoint], Mission)> {
        (!self.waypoints.is_empty()).then_some((self.waypoints.as_slice(), self.mission))
    }
}

/// The waypoints of `settings`, or why one cannot be flown, by its place in the list. A path
/// manager refuses the same.
fn waypoints(settings: &PlannerSettings) -> Result<Vec<Waypoint>, String> {
    let count = settings.waypoints.len();
    if count > MOST_WAYPOINTS {
        return Err(format!("there are {count} waypoints: a mission has room for at most {MOST_WAYPOINTS}"));
    }
    settings.waypoints.iter().enumerate().map(|(index, waypoint)| waypoint.checked(index)).collect()
}

impl WaypointSettings {
    /// As a waypoint, if it can be flown; `index` is its place in the list.
    fn checked(&self, index: usize) -> Result<Waypoint, String> {
        let Self { position, yaw, speed, hold_seconds, hold_forever } = *self;
        let name = |field: &str| format!("waypoints[{index}].{field}");
        if !position.iter().all(|value| value.is_finite()) {
            return Err(format!("{} is {position:?}: each must be a finite number", name("position")));
        }
        if !yaw.is_finite() {
            return Err(format!("{} is {yaw}: it must be a finite number", name("yaw")));
        }
        if !(speed.is_finite() && speed > 0.0) {
            return Err(format!("{} is {speed}: it must be a finite number more than zero", name("speed")));
        }
        if !(hold_seconds.is_finite() && hold_seconds >= 0.0) {
            return Err(format!("{} is {hold_seconds}: it must be a finite number, 0 or more", name("hold_seconds")));
        }
        Ok(Waypoint { position, yaw, speed, hold_seconds, hold_forever })
    }
}
