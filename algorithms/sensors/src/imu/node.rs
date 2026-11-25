//! The IMU as a node: it hears a body's mounts and sends what it reads of its own.
//!
//! It runs when mounts arrive, and reads every mounts waiting, in order, so that its clock sees
//! each of their times. A mount it refuses is reported as the node's error, and nothing is sent
//! for it.
use super::{Imu, ImuSettings};
use triq::prelude::*;
use triq_message_types::{self as wire, Mounts};

#[derive(Ports)]
pub struct ImuPorts {
    pub mounts: Input<Mounts>,
    /// One for each reading, with the time of the mounts it was read from. Whoever integrates
    /// them needs every one, so 256 wait for each input where an output's usual is 32: at 400 Hz
    /// that is 0.64 s for a node the machine kept from running, where it was 0.08 s.
    #[port(queue = 256)]
    pub reading: Output<wire::Imu>,
}

pub struct ImuNode {
    imu: Imu,
}

impl Node for ImuNode {
    type Ports = ImuPorts;
    type Params = ImuSettings;

    fn new(settings: ImuSettings) -> triq::Result<Self> {
        Ok(Self { imu: Imu::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut ImuPorts) -> triq::Result {
        let mut refused = None;
        while let Some(mounts) = ports.mounts.recv()? {
            match self.imu.read(&mounts) {
                Ok(Some(reading)) => _ = ports.reading.send(reading)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The IMU starts again with the new settings, as a new one would.
    fn set_params(&mut self, settings: ImuSettings) -> triq::Result {
        self.imu = Imu::new(settings).map_err(Error::Mismatch)?;
        Ok(())
    }
}
