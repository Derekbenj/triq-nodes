//! That as a node: it hears how something moves on `motion`, and sends a list of one body where
//! it is on `bodies`, for the newest motion it has. A motion it cannot draw is reported as the
//! node's error, and nothing is sent for it.
use super::{Shown, ShownSettings};
use triq::prelude::*;
use triq_message_types::{Body, Motion, World};

#[derive(Ports)]
pub struct ShownPorts {
    /// What is drawn: a body's `state`, or an estimator's `estimate`.
    pub motion: Input<Motion>,
    #[port(subscribers = 8)]
    pub bodies: Output<[Body], World>,
}

pub struct ShownNode {
    shown: Shown,
}

impl Node for ShownNode {
    type Ports = ShownPorts;
    type Params = ShownSettings;

    fn new(settings: ShownSettings) -> triq::Result<Self> {
        Ok(Self { shown: Shown::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut ShownPorts) -> triq::Result {
        let Some(motion) = ports.motion.latest()? else { return Ok(()) };
        let (body, world) = self.shown.body(&motion).map_err(Error::Other)?;
        ports.bodies.send_slice_with(&[body], world)?;
        Ok(())
    }

    fn set_params(&mut self, settings: ShownSettings) -> triq::Result {
        self.shown = Shown::new(settings).map_err(Error::Mismatch)?;
        Ok(())
    }
}
