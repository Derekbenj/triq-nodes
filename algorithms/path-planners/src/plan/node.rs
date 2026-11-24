//! The plan as a node: it hears nothing, and sends its mission once a second, so that a path
//! manager that starts late, or starts again, hears it. A manager takes the same revision, repeat
//! and waypoints as the same mission, so this changes nothing for one that is flying it.
use super::{Plan, PlannerSettings};
use std::time::Duration;
use triq::prelude::*;
use triq_message_types::{Mission, Waypoint};

/// How often it sends its mission.
const EVERY: Duration = Duration::from_secs(1);

#[derive(Ports)]
pub struct PlannerPorts {
    pub mission: Output<[Waypoint], Mission>,
}

pub struct PlannerNode {
    plan: Plan,
}

impl Node for PlannerNode {
    type Ports = PlannerPorts;
    type Params = PlannerSettings;

    fn new(settings: PlannerSettings) -> triq::Result<Self> {
        Ok(Self { plan: Plan::new(&settings).map_err(Error::Mismatch)? })
    }

    fn trigger(&self) -> Trigger {
        Trigger::Every(EVERY)
    }

    fn run(&mut self, ports: &mut PlannerPorts) -> triq::Result {
        if let Some((waypoints, mission)) = self.plan.mission() {
            ports.mission.send_slice_with(waypoints, mission)?;
        }
        Ok(())
    }

    /// New settings are sent from the next second on.
    fn set_params(&mut self, settings: PlannerSettings) -> triq::Result {
        self.plan.set(&settings).map_err(Error::Mismatch)
    }
}
