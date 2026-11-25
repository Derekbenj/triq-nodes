//! The route as a node: it hears how the vehicle moves and the mission to fly, and sends where
//! the vehicle should be and what it is doing.
//!
//! It runs when either input has something. It takes the newest mission, then answers every
//! estimate waiting, in order, each with a trajectory and a navigation of the estimate's time,
//! from its first mission on, landed too. A mission it cannot fly, or an estimate whose time is not
//! a number, is reported as the node's error and changes nothing; so is the reason it holds where
//! it is, while the way on cannot be made. A waypoint of the mission it flies that later settings
//! put lower than its least height, which it flies at that height, is reported once, when it
//! becomes so, and never in place of a refusal: then in the next run.
use super::{Refusal, Route, RouteSettings};
use triq::prelude::*;
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint};

#[derive(Ports)]
pub struct ManagerPorts {
    /// How the vehicle moves: a body's truth, or an estimator's estimate.
    pub estimate: Input<Motion>,
    /// What to fly. A planner sends it again and again, so that it is heard after a start.
    pub mission: Input<[Waypoint], Mission>,
    /// For each estimate answered, with its time.
    pub trajectory: Output<Trajectory>,
    pub navigation: Output<Navigation>,
}

pub struct ManagerNode {
    route: Route,
    /// The waypoint lower than its least height it last reported, while it is so.
    low: Option<Refusal>,
}

impl Node for ManagerNode {
    type Ports = ManagerPorts;
    type Params = RouteSettings;

    fn new(settings: RouteSettings) -> triq::Result<Self> {
        Ok(Self { route: Route::new(settings).map_err(Error::Mismatch)?, low: None })
    }

    fn run(&mut self, ports: &mut ManagerPorts) -> triq::Result {
        let mut refused = None;
        if let Some(mission) = ports.mission.latest()?
            && let Err(refusal) = self.route.hear(&mission, *mission.header())
        {
            refused = Some(refusal.to_string());
        }
        while let Some(estimate) = ports.estimate.recv()? {
            match self.route.step(&estimate) {
                Ok(Some((trajectory, navigation))) => {
                    ports.trajectory.send(trajectory)?;
                    ports.navigation.send(navigation)?;
                }
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        let low = self.route.low();
        if low.is_none() {
            self.low = None;
        } else if low != self.low && refused.is_none() {
            refused = low.map(|low| format!("of the mission it flies, {low}; it flies it at min_height"));
            self.low = low;
        }
        if let Some(error) = self.route.stuck() {
            refused = Some(format!("it holds where it is, as the way on cannot be made, until told to fly: {error}"));
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The new settings replace all of the old, and take the next estimate; an action is done at
    /// once, from what was sent last.
    fn set_params(&mut self, settings: RouteSettings) -> triq::Result {
        self.route.set(settings).map_err(Error::Mismatch)
    }
}
