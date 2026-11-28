//! The pilot over a mission as a node: it hears how the vehicle moves, a game controller and
//! the mission's commands, and sends the cascade the commands of whichever has the vehicle.
//!
//! It runs when any input has something. It takes the controller's newest state, answers every
//! estimate waiting, in order, and then passes on every command of the mission that waits, if
//! the mission has the vehicle. A command of its own that nothing hears leaves the commander
//! holding nothing.
use super::{Override, OverrideSettings};
use triq::prelude::*;
use triq_message_types::{ControlCommand, Motion, XboxState};

#[derive(Ports)]
pub struct OverridePorts {
    /// How the vehicle moves: a body's truth, or an estimator's estimate.
    pub estimate: Input<Motion>,
    /// A game controller: an `xbox` node's `state`.
    pub controller: Input<XboxState>,
    /// What flies the vehicle while the sticks are at rest: a follower's `command`.
    pub mission: Input<ControlCommand>,
    /// The mission's commands, as they come; or, while the pilot has the vehicle, the
    /// commander's, one for each estimate, in the mode `VELOCITY_ALTITUDE_YAW_RATE`.
    pub command: Output<ControlCommand>,
}

pub struct OverrideNode {
    flown: Override,
}

impl Node for OverrideNode {
    type Ports = OverridePorts;
    type Params = OverrideSettings;

    fn new(settings: OverrideSettings) -> triq::Result<Self> {
        Ok(Self { flown: Override::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut OverridePorts) -> triq::Result {
        if let Some(state) = ports.controller.latest()? {
            self.flown.hear(*state);
        }
        let mut refused = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.flown.answer(&estimate) {
                Ok(Some(command)) => {
                    if ports.command.send(command)? == 0 {
                        self.flown.unheard();
                    }
                }
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        while let Some(command) = ports.mission.recv()? {
            if let Some(passed) = self.flown.told(*command) {
                ports.command.send(passed)?;
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The new settings are taken from the next estimate; whose the vehicle is stays.
    fn set_params(&mut self, settings: OverrideSettings) -> triq::Result {
        self.flown.set_settings(settings).map_err(Error::Mismatch)
    }
}
