//! The quaternion controller as a node: it hears how the vehicle moves and the attitude to hold,
//! and sends the wrench to hold it with.
//!
//! It runs when either input has something. It takes the newest command, then answers every
//! estimate waiting, in order, with `dt` from the estimates' own times, as `following.rs` says.
//! What it cannot answer it does not: the body it drives stops its rotors by itself when it
//! hears nothing.
use super::{QuaternionController, QuaternionSettings};
use crate::following::{Following, Moment};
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
    controller: QuaternionController,
    following: Following<AttitudeCommand>,
}

impl QuaternionNode {
    /// The wrench for one estimate, if there is one to send.
    fn answer(&mut self, estimate: &Motion) -> std::result::Result<Option<Wrench>, String> {
        match self.following.moment(estimate.time)? {
            Moment::Again => Ok(None),
            Moment::Start => {
                self.controller.reset();
                Ok(None)
            }
            Moment::Step { dt, told } => {
                let wrench = self.controller.step(estimate, &told, dt)?;
                self.following.answered(estimate.time);
                Ok(Some(wrench))
            }
        }
    }
}

impl Node for QuaternionNode {
    type Ports = QuaternionPorts;
    type Params = QuaternionSettings;

    fn new(settings: QuaternionSettings) -> triq::Result<Self> {
        let following = Following::new(settings.timeout);
        let controller = QuaternionController::new(settings).map_err(Error::Mismatch)?;
        Ok(Self { controller, following })
    }

    fn run(&mut self, ports: &mut QuaternionPorts) -> triq::Result {
        if let Some(command) = ports.attitude.latest()? {
            self.following.hear(*command);
        }
        let mut refused = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.answer(&estimate) {
                Ok(Some(wrench)) => _ = ports.wrench.send(wrench)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The loops start again with the new settings; the command and the time stay.
    fn set_params(&mut self, settings: QuaternionSettings) -> triq::Result {
        let timeout = settings.timeout;
        self.controller = QuaternionController::new(settings).map_err(Error::Mismatch)?;
        self.following.set_timeout(timeout);
        Ok(())
    }
}
