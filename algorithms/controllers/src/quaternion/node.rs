//! The quaternion controller as a node: it hears how the vehicle moves and the attitude to hold,
//! and sends the wrench to hold it with.
//!
//! It runs when either input has something. It takes the newest command, then answers every
//! estimate waiting, in order, with `dt` from the estimates' own times, as `following.rs` says.
//! Told there is nothing to hold, it lets go and sends nothing, and the body it drives stops its
//! rotors by itself when it hears nothing. When its commands stop coming with no goodbye, it
//! holds the vehicle level, stopping its rise or fall, and says so on the node, once.
use super::{QuaternionController, QuaternionSettings};
use crate::Following;
use triq::prelude::*;
use triq_message_types::{AttitudeCommand, Motion, Wrench};

#[derive(Ports)]
pub struct QuaternionPorts {
    /// How the vehicle moves: a body's truth, or an estimator's estimate.
    pub estimate: Input<Motion>,
    pub attitude: Input<AttitudeCommand>,
    /// For each estimate answered, with its time.
    pub wrench: Output<Wrench>,
}

pub struct QuaternionNode {
    following: Following<QuaternionController>,
}

impl Node for QuaternionNode {
    type Ports = QuaternionPorts;
    type Params = QuaternionSettings;

    fn new(settings: QuaternionSettings) -> triq::Result<Self> {
        let timeout = settings.timeout;
        let controller = QuaternionController::new(settings).map_err(Error::Mismatch)?;
        Ok(Self { following: Following::new(controller, timeout) })
    }

    fn run(&mut self, ports: &mut QuaternionPorts) -> triq::Result {
        if let Some(command) = ports.attitude.latest()? {
            self.following.hear(*command);
        }
        let mut said = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.following.answer(&estimate) {
                Ok(Some(wrench)) => _ = ports.wrench.send(wrench)?,
                Ok(None) => {}
                Err(problem) => said = Some(problem),
            }
        }
        // That it holds is said once, and before a refusal, which is said again if it recurs.
        said = self.following.take_news().or(said);
        said.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The loops start again with the new settings; what it follows and the time stay.
    fn set_params(&mut self, settings: QuaternionSettings) -> triq::Result {
        let timeout = settings.timeout;
        self.following.set(QuaternionController::new(settings).map_err(Error::Mismatch)?, timeout);
        Ok(())
    }
}
