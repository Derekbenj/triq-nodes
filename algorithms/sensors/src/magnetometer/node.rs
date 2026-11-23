//! The magnetometer as a node: it hears a body's mounts and sends what it reads of its own.
//!
//! It runs when mounts arrive, and reads every mounts waiting, in order, so that its clock sees
//! each of their times. A mount it refuses is reported as the node's error, and nothing is sent
//! for it.
use super::{Magnetometer, MagnetometerSettings};
use triq::prelude::*;
use triq_message_types::{self as wire, Mounts};

#[derive(Ports)]
pub struct MagnetometerPorts {
    pub mounts: Input<Mounts>,
    /// One for each reading, with the time of the mounts it was read from.
    pub reading: Output<wire::Magnetometer>,
}

pub struct MagnetometerNode {
    magnetometer: Magnetometer,
}

impl Node for MagnetometerNode {
    type Ports = MagnetometerPorts;
    type Params = MagnetometerSettings;

    fn new(settings: MagnetometerSettings) -> triq::Result<Self> {
        Ok(Self { magnetometer: Magnetometer::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut MagnetometerPorts) -> triq::Result {
        let mut refused = None;
        while let Some(mounts) = ports.mounts.recv()? {
            match self.magnetometer.read(&mounts) {
                Ok(Some(reading)) => _ = ports.reading.send(reading)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The magnetometer starts again with the new settings, as a new one would.
    fn set_params(&mut self, settings: MagnetometerSettings) -> triq::Result {
        self.magnetometer = Magnetometer::new(settings).map_err(Error::Mismatch)?;
        Ok(())
    }
}
