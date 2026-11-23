//! The barometer as a node: it hears a body's mounts and sends what it reads of its own.
//!
//! It runs when mounts arrive, and reads every mounts waiting, in order, so that its clock sees
//! each of their times. A mount it refuses is reported as the node's error, and nothing is sent
//! for it.
use super::{Barometer, BarometerSettings};
use triq::prelude::*;
use triq_message_types::{self as wire, Mounts};

#[derive(Ports)]
pub struct BarometerPorts {
    pub mounts: Input<Mounts>,
    /// One for each reading, with the time of the mounts it was read from.
    pub reading: Output<wire::Barometer>,
}

pub struct BarometerNode {
    barometer: Barometer,
}

impl Node for BarometerNode {
    type Ports = BarometerPorts;
    type Params = BarometerSettings;

    fn new(settings: BarometerSettings) -> triq::Result<Self> {
        Ok(Self { barometer: Barometer::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut BarometerPorts) -> triq::Result {
        let mut refused = None;
        while let Some(mounts) = ports.mounts.recv()? {
            match self.barometer.read(&mounts) {
                Ok(Some(reading)) => _ = ports.reading.send(reading)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The barometer starts again with the new settings, as a new one would.
    fn set_params(&mut self, settings: BarometerSettings) -> triq::Result {
        self.barometer = Barometer::new(settings).map_err(Error::Mismatch)?;
        Ok(())
    }
}
