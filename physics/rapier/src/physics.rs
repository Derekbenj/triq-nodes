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

/// How long a world faster than the wall clock keeps the wall clock's pace after something was
/// changed on its runtime: a node made or removed, a connection, settings, or a node saying that
/// something new is wrong. What a person does with a tool is then done, and seen, at a person's
/// pace.
pub const ATTENTION: Duration = Duration::from_secs(5);

/// What a world in step is told of the step it has taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    /// Someone has yet to answer it: ask again.
    Wait,
    /// Everyone who answers has: take the next.
    Go,
    /// No one answers: there is nothing to be in step with, and the world keeps the wall clock's
    /// pace.
    NoOne,
}

/// How many times a world in step asks again at once whether it has been answered, and how long
/// it then lets go between asking.
const SPINS: u32 = 200;
const LOOK: Duration = Duration::from_micros(20);

/// How often a world faster than the wall clock looks whether something was changed.
const GLANCE: Duration = Duration::from_millis(100);

/// How long a step of `dt` seconds of the world's time takes of the wall clock, for a world that
/// goes `speed` times as fast as it.
pub fn step_takes(dt: f64, speed: f64) -> Duration {
    Duration::from_secs_f64(dt / speed)
}

/// Whether something was lately changed on a runtime, by its revision, which moves when
/// something is.
#[derive(Debug, Clone, Copy)]
pub struct Attention {
    revision: u64,
    until: Option<Instant>,
}

impl Attention {
    /// None yet, for a runtime at `revision`.
    pub fn new(revision: u64) -> Self {
        Self { revision, until: None }
    }

    /// The runtime is at `revision` at `now`: whether it moved within [`ATTENTION`] before.
    pub fn given(&mut self, revision: u64, now: Instant) -> bool {
        if revision != self.revision {
            (self.revision, self.until) = (revision, Some(now + ATTENTION));
        }
        self.until.is_some_and(|until| now < until)
    }
}

/// When the step after one due at `due`, and taken at `now`, is due: a step after `due`, so that a
/// late wake is caught up, unless `now` is more than [`CATCH_UP`] late. Then a step after `now`,
/// and the time it was late is let go.
pub fn next_step(due: Instant, step: Duration, now: Instant) -> Instant {
    if now.saturating_duration_since(due) > CATCH_UP { now + step } else { due + step }
}

/// The pace of a world that steps itself: its speed, or the wall clock's own while something was
/// lately changed on its runtime.
struct Pace {
    speed: f64,
    attention: Attention,
    /// When it last looked at the runtime's revision, and what it made of it.
    glanced: Instant,
    attending: bool,
}

impl Pace {
    fn new(runtime: &Runtime, speed: f64) -> Self {
        let attention = Attention::new(runtime.inventory().revision);
        Self { speed, attention, glanced: Instant::now(), attending: false }
    }

    /// How many times the wall clock's pace the world goes at `now`. A world no faster than the
    /// wall clock is not held back for anyone, and does not look.
    fn speed(&mut self, runtime: &Runtime, now: Instant) -> f64 {
        if self.speed <= 1.0 {
            return self.speed;
        }
        if now.saturating_duration_since(self.glanced) >= GLANCE {
            self.glanced = now;
            self.attending = self.attention.given(runtime.inventory().revision, now);
        }
        if self.attending { 1.0 } else { self.speed }
    }
}

/// A world whose bodies are nodes of the program's runtime, which the program steps.
pub struct Physics<'r> {
    runtime: &'r Runtime,
    /// Seconds of its time it steps through in a second of the wall clock, when it steps itself.
    speed: f64,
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
        Ok(Self { runtime, speed: settings.speed, world: World::new(1.0 / settings.rate_hz), kinds, ports })
    }

    /// Step the world on the wall clock, at its rate and its speed, until the runtime is asked to
    /// stop. A step is taken once the wall clock reaches the world's time after it, over its
    /// speed. Woken late, it steps without waiting until it has caught up, as long as it is no
    /// more than [`CATCH_UP`] behind; further behind than that, the world's time slips behind.
    ///
    /// A world faster than the wall clock keeps the wall clock's pace for [`ATTENTION`] after
    /// something was changed on its runtime, and then goes on at its speed.
    pub fn run(&mut self) -> triq::Result {
        let mut pace = Pace::new(self.runtime, self.speed);
        let mut due = Instant::now() + step_takes(self.world.dt(), self.speed);
        while !self.runtime.stopping() {
            let now = Instant::now();
            if now < due {
                std::thread::sleep(due - now);
                continue;
            }
            self.step()?;
            due = next_step(due, step_takes(self.world.dt(), pace.speed(self.runtime, now)), now);
        }
        Ok(())
    }

    /// Step the world in step with whatever answers it, until the runtime is asked to stop: after
    /// each step it asks `answered`, with the step's time and how long it has waited, until that
    /// says to go, and then takes the next. So it goes as fast as it is answered, however fast or
    /// slow that is, and nothing that answers falls behind it. `answered` says when to wait no
    /// longer for what does not answer.
    ///
    /// It goes no faster than the wall clock for [`ATTENTION`] after something was changed on its
    /// runtime, as [`Physics::run`] does, and while it is told that no one answers.
    pub fn run_in_step(&mut self, mut answered: impl FnMut(f64, Duration) -> triq::Result<Answer>) -> triq::Result {
        let mut pace = Pace::new(self.runtime, f64::INFINITY);
        let (mut due, mut alone) = (Instant::now(), false);
        while !self.runtime.stopping() {
            let now = Instant::now();
            let unhurried = alone || pace.speed(self.runtime, now) == 1.0;
            if unhurried && now < due {
                std::thread::sleep(due - now);
                continue;
            }
            self.step()?;
            let (time, since) = (self.time(), Instant::now());
            let mut asked = 0u32;
            let answer = loop {
                match answered(time, since.elapsed())? {
                    Answer::Wait if !self.runtime.stopping() => {}
                    answer => break answer,
                }
                // An answer comes in tens of microseconds: it asks again at once a few times, and
                // then lets the machine do something else between.
                asked += 1;
                if asked < SPINS { std::thread::yield_now() } else { std::thread::sleep(LOOK) }
            };
            alone = answer == Answer::NoOne;
            // At the wall clock's pace a step is due a step after the last was; otherwise now.
            let step = step_takes(self.world.dt(), 1.0);
            due = if unhurried { next_step(due, step, now) } else { Instant::now() + step };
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
