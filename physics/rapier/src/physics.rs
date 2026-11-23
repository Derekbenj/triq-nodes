//! The world and its bodies as nodes: each step does what was asked of the bodies, drives them,
//! steps the world, and sends how they move.
use crate::kinds::double_integrator::DoubleIntegrator;
use crate::kinds::fixed_wing::FixedWing;
use crate::kinds::multirotor::Multirotor;
use crate::kinds::single_integrator::SingleIntegrator;
use crate::kinds::unicycle::Unicycle;
use crate::kinds::{Bodies, BodiesOf};
use crate::world::World;
use crate::{WORLD, WorldSettings};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types as wire;

/// How far behind the wall clock the world may fall and still catch up, by stepping without
/// waiting. Further behind, it lets the rest go: a world that cannot keep up would otherwise
/// fall further behind with every step it races to catch up.
pub const CATCH_UP: Duration = Duration::from_millis(100);

/// When the step after one due at `due`, and taken at `now`, is due: a step after `due`, so that a
/// late wake is caught up, unless `now` is more than [`CATCH_UP`] late. Then a step after `now`,
/// and the time it was late is let go.
pub fn next_step(due: Instant, step: Duration, now: Instant) -> Instant {
    if now.saturating_duration_since(due) > CATCH_UP { now + step } else { due + step }
}

/// A world whose bodies are nodes of the program's runtime, which the program steps.
pub struct Physics<'r> {
    runtime: &'r Runtime,
    world: World,
    /// The bodies of each kind.
    kinds: Vec<Box<dyn Bodies>>,
    ports: WorldPorts,
}

/// The world's own node, `world`.
#[derive(Ports)]
struct WorldPorts {
    /// Every body, paused or not, each step.
    bodies: Output<[wire::Body], wire::World>,
}

impl<'r> Physics<'r> {
    /// A world with `settings`, offering its kinds on `runtime`, and its own node there.
    pub(crate) fn new(runtime: &'r Runtime, settings: WorldSettings) -> triq::Result<Self> {
        settings.check().map_err(Error::Mismatch)?;
        let kinds: Vec<Box<dyn Bodies>> = vec![
            Box::new(BodiesOf::<SingleIntegrator>::offer(runtime)?),
            Box::new(BodiesOf::<DoubleIntegrator>::offer(runtime)?),
            Box::new(BodiesOf::<Unicycle>::offer(runtime)?),
            Box::new(BodiesOf::<Multirotor>::offer(runtime)?),
            Box::new(BodiesOf::<FixedWing>::offer(runtime)?),
        ];
        let ports = runtime.attach(WORLD)?;
        Ok(Self { runtime, world: World::new(1.0 / settings.rate_hz), kinds, ports })
    }

    /// Step the world on the wall clock, at its rate, until the runtime is asked to stop. A step
    /// is taken once the wall clock reaches the world's time after it. Woken late, it steps
    /// without waiting until it has caught up, as long as it is no more than [`CATCH_UP`] behind;
    /// further behind than that, the world's time slips behind the wall clock's.
    pub fn run(&mut self) -> triq::Result {
        let step = Duration::from_secs_f64(self.world.dt());
        let mut due = Instant::now() + step;
        while !self.runtime.stopping() {
            let now = Instant::now();
            if now < due {
                std::thread::sleep(due - now);
                continue;
            }
            self.step()?;
            due = next_step(due, step, now);
        }
        Ok(())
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
