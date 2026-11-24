//! The velocity commander as a node: it hears how the vehicle moves and a game controller, and
//! sends the cascade what to fly.
//!
//! It runs when either input has something. It takes the controller's newest state, then answers
//! every estimate waiting, in order, each with its time: from the first connected controller on,
//! with a pilot or without. A command that nothing hears leaves it holding nothing.
use super::{Pilot, PilotSettings};
use triq::prelude::*;
use triq_message_types::{ControlCommand, Motion, XboxState};

#[derive(Ports)]
pub struct PilotPorts {
    /// How the vehicle moves: a body's truth, or an estimator's estimate.
    pub estimate: Input<Motion>,
    /// A game controller: an `xbox` node's `state`.
    pub controller: Input<XboxState>,
    /// For each estimate answered, with its time: north and east velocity, the height to hold as
    /// a down, and a yaw rate, in the mode `VELOCITY_ALTITUDE_YAW_RATE`.
    pub command: Output<ControlCommand>,
}

pub struct PilotNode {
    pilot: Pilot,
}

impl Node for PilotNode {
    type Ports = PilotPorts;
    type Params = PilotSettings;

    fn new(settings: PilotSettings) -> triq::Result<Self> {
        Ok(Self { pilot: Pilot::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut PilotPorts) -> triq::Result {
        if let Some(state) = ports.controller.latest()? {
            self.pilot.hear(*state);
        }
        let mut refused = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.pilot.answer(&estimate) {
                Ok(Some(command)) => {
                    if ports.command.send(command)? == 0 {
                        self.pilot.unheard();
                    }
                }
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The new settings are taken from the next estimate; what it holds and heard stays.
    fn set_params(&mut self, settings: PilotSettings) -> triq::Result {
        self.pilot.set_settings(settings).map_err(Error::Mismatch)
    }
}
