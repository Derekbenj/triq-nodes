//! The world and its bodies as nodes: each step does what was asked of the bodies, drives them,
//! steps the world, and sends how they move.
use crate::kinds::double_integrator::DoubleIntegrator;
use crate::kinds::multirotor::Multirotor;
use crate::kinds::single_integrator::SingleIntegrator;
use crate::kinds::unicycle::Unicycle;
use crate::kinds::{Bodies, Served};
use crate::world::World;
use crate::{WORLD, WorldSettings};
use triq::prelude::*;
use triq_message_types as wire;

/// A world whose bodies are nodes of the program's runtime, which the program steps.
pub struct Physics<'r> {
    runtime: &'r Runtime,
    world: World,
    /// The bodies of each kind.
    kinds: Vec<Box<dyn Served>>,
    ports: WorldPorts,
}

/// The world's own node, `world`.
#[derive(Ports)]
pub struct WorldPorts {
    /// Every body, paused or not, each step.
    pub bodies: Output<[wire::Body], wire::World>,
}

impl<'r> Physics<'r> {
    /// A world with `settings`, offering its kinds on `runtime`, and its own node there.
    pub(crate) fn new(runtime: &'r Runtime, settings: WorldSettings) -> triq::Result<Self> {
        settings.check().map_err(Error::Mismatch)?;
        let kinds: Vec<Box<dyn Served>> = vec![
            Box::new(Bodies::<SingleIntegrator>::offer(runtime)?),
            Box::new(Bodies::<DoubleIntegrator>::offer(runtime)?),
            Box::new(Bodies::<Unicycle>::offer(runtime)?),
            Box::new(Bodies::<Multirotor>::offer(runtime)?),
        ];
        let ports = runtime.attach(WORLD)?;
        Ok(Self { runtime, world: World::new(1.0 / settings.rate_hz), kinds, ports })
    }

    /// Seconds since the world started.
    pub fn time(&self) -> f64 {
        self.world.time()
    }

    /// One step of the world: do what was asked of the bodies, push each as its model asks, step
    /// the world, and send how each body moves and the list of them all. What goes wrong with a
    /// body is said on its node; what goes wrong with the list is returned.
    pub fn step(&mut self) -> triq::Result {
        for kind in &mut self.kinds {
            kind.serve(&mut self.world, self.runtime);
        }
        for kind in &mut self.kinds {
            kind.drive(&mut self.world, self.runtime);
        }
        self.world.step();
        let mut listed = Vec::new();
        for kind in &mut self.kinds {
            kind.send(&mut self.world, self.runtime, &mut listed);
        }
        self.ports.bodies.send_slice_with(&listed, wire::World { time: self.world.time() })?;
        Ok(())
    }
}
