//! The chase as a node: it hears how a body moves on `motion`, and a controller on `controller`
//! if one is wired, and sends where its camera is on `mounts`, one mount, for each motion. A
//! camera that rides a body's mounts rides it. A motion it cannot use is reported as the node's
//! error, and nothing is sent for it.
use super::{Chase, ChaseSettings};
use triq::prelude::*;
use triq_message_types::{Motion, Mounts, XboxState};

#[derive(Ports)]
pub struct ChasePorts {
    /// How the body it follows moves: a body's `state`, or an estimator's `estimate`.
    pub motion: Input<Motion>,
    pub controller: Input<XboxState>,
    #[port(subscribers = 8)]
    pub mounts: Output<Mounts>,
}

pub struct ChaseNode {
    chase: Chase,
    /// The last a controller said.
    controller: Option<XboxState>,
}

impl Node for ChaseNode {
    type Ports = ChasePorts;
    type Params = ChaseSettings;

    fn new(settings: ChaseSettings) -> triq::Result<Self> {
        Ok(Self { chase: Chase::new(settings).map_err(Error::Mismatch)?, controller: None })
    }

    fn run(&mut self, ports: &mut ChasePorts) -> triq::Result {
        if let Some(controller) = ports.controller.latest()? {
            self.controller = Some(*controller);
        }
        let mut refused = None;
        while let Some(motion) = ports.motion.recv()? {
            match self.chase.step(&motion, self.controller.as_ref()) {
                Ok(camera) => _ = ports.mounts.send(Mounts::new(&[camera]))?,
                Err(why) => refused = Some(why),
            }
        }
        refused.map_or(Ok(()), |why| Err(Error::Other(why)))
    }

    /// The camera is where the new settings say, from where it is.
    fn set_params(&mut self, settings: ChaseSettings) -> triq::Result {
        self.chase.set(settings).map_err(Error::Mismatch)
    }
}
