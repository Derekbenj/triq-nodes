//! The signal generator as a node: it hears how the vehicle moves, for the time alone, and sends
//! a cascade what to hold.
//!
//! It runs on input, and answers every estimate waiting, in order, each with its time.
use super::{SignalGenerator, SignalSettings};
use triq::prelude::*;
use triq_message_types::{ControlCommand, Motion};

#[derive(Ports)]
pub struct SignalPorts {
    /// How the vehicle moves: only its time is used, as the signal's clock.
    pub estimate: Input<Motion>,
    /// For each estimate answered, with its time, in the mode the settings name.
    pub command: Output<ControlCommand>,
}

pub struct SignalNode {
    generator: SignalGenerator,
}

impl Node for SignalNode {
    type Ports = SignalPorts;
    type Params = SignalSettings;

    fn new(settings: SignalSettings) -> triq::Result<Self> {
        Ok(Self { generator: SignalGenerator::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut SignalPorts) -> triq::Result {
        let mut refused = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.generator.answer(estimate.time) {
                Ok(Some(command)) => _ = ports.command.send(command)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The signal starts again with the new settings, from the next estimate.
    fn set_params(&mut self, settings: SignalSettings) -> triq::Result {
        self.generator = SignalGenerator::new(settings).map_err(Error::Mismatch)?;
        Ok(())
    }
}
