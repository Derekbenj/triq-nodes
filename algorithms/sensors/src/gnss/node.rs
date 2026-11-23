//! The receiver as a node: it hears a body's mounts and sends what it reads of its own, late by
//! its latency.
//!
//! It runs when mounts arrive, and reads every mounts waiting, in order, so that its clock sees
//! each of their times; what is due by each is sent then. A mount it refuses is reported as the
//! node's error, and nothing is sent for it.
use super::{Gnss, GnssSettings};
use triq::prelude::*;
use triq_message_types::{self as wire, Mounts};

#[derive(Ports)]
pub struct GnssPorts {
    pub mounts: Input<Mounts>,
    /// One for each reading, with the time of the mounts it was read from, sent `latency` later.
    pub reading: Output<wire::Gnss>,
}

pub struct GnssNode {
    gnss: Gnss,
}

impl Node for GnssNode {
    type Ports = GnssPorts;
    type Params = GnssSettings;

    fn new(settings: GnssSettings) -> triq::Result<Self> {
        Ok(Self { gnss: Gnss::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut GnssPorts) -> triq::Result {
        let mut refused = None;
        while let Some(mounts) = ports.mounts.recv()? {
            match self.gnss.read(&mounts) {
                Ok(readings) => {
                    for reading in readings {
                        ports.reading.send(reading)?;
                    }
                }
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The receiver starts again with the new settings, as a new one would: what it held is
    /// dropped.
    fn set_params(&mut self, settings: GnssSettings) -> triq::Result {
        self.gnss = Gnss::new(settings).map_err(Error::Mismatch)?;
        Ok(())
    }
}
