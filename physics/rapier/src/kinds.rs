//! What a kind of body is, and the bodies of one kind.
//!
//! A kind is a model, and the ports of a body of it: what it hears, and `state` and `mounts`,
//! which every body sends. Each kind's file says how what it hears becomes what its model is
//! told. The bodies of a kind are nodes the program runs itself: [`BodiesOf`] a kind does what is
//! asked of them, drives each as its model asks, and sends how each moves, and the world's step
//! goes through the bodies of every kind as [`Bodies`].
pub mod double_integrator;
pub mod fixed_wing;
pub mod multirotor;
pub mod single_integrator;
pub mod unicycle;

use crate::Settings;
use crate::held::Now;
use crate::world::{self, Handle, Start, World};
use serde::Serialize;
use serde::de::DeserializeOwned;
use std::collections::BTreeMap;
use triq::{Local, LocalFactory, Output, Ports, Runtime};
use triq_message_types::{self as wire, MOUNTS, Mounts};
use triq_models::mount::Mount;
use triq_models::{Actuation, Blueprint, Motion};

/// A kind of body: its model, and how what it hears drives the model.
pub trait Kind: 'static {
    /// What a program asks for one by.
    const NAME: &'static str;
    /// What it is drawn as: one of `shapes`.
    const SHAPE: u32;
    /// What it hears, and its `state` and `mounts`.
    type Ports: Ports;
    /// Its model's settings.
    type Model: Clone + PartialEq + Serialize + DeserializeOwned + Default + Send + 'static;
    /// What it last heard on each input.
    type Heard: Default;
    /// What its model remembers from one step to the next.
    type Memory;

    /// What a body of these settings is, and what its model remembers at the start, or why
    /// they cannot be a body.
    fn make(settings: &Self::Model) -> Result<(Blueprint, Self::Memory), String>;
    /// How a body of `settings` starts, and what its model remembers there, from `memory`, what
    /// `make` gave; or why it cannot start so. It is asked when the body is made and when its
    /// start changes, and at no other time. Unless a kind says otherwise, it starts level, going
    /// forward at its speed, with `memory` as it is.
    fn start(settings: &Settings<Self::Model>, memory: Self::Memory) -> Result<(Start, Self::Memory), String> {
        Ok((settings.level_start(), memory))
    }
    /// How large a body of these settings is drawn: the width of the smallest ball about its
    /// centre that holds it. Unless a kind says otherwise, the ball holds its collider.
    fn size(settings: &Self::Model, blueprint: &Blueprint) -> f64 {
        let _ = settings;
        world::size(&blueprint.shape)
    }
    /// What its model remembers once its settings change while it moves on: from what it
    /// remembered, what fits the new settings, and the rest from `memory`, what `make` gave for
    /// them. Unless a kind says otherwise, all of it is `memory`.
    fn carry(remembered: &Self::Memory, memory: Self::Memory) -> Self::Memory {
        let _ = remembered;
        memory
    }
    /// Take what came on its inputs since the last step, as heard at `step`.
    fn hear(ports: &Self::Ports, heard: &mut Self::Heard, step: u64) -> triq::Result;
    /// Whether its model is told anything now: something an input heard lately.
    fn told(heard: &Self::Heard, now: Now) -> bool;
    /// What its model asks of the world for the next step of `dt`, moving as `motion` says,
    /// told what it heard lately.
    fn drive(
        settings: &Self::Model,
        memory: &mut Self::Memory,
        heard: &Self::Heard,
        now: Now,
        motion: &Motion,
        dt: f64,
    ) -> Actuation;
    /// Where it sends how it moves, and how its mounts do.
    fn outputs(ports: &Self::Ports) -> (&Output<wire::Motion>, &Output<Mounts>);
}

/// The bodies of kind `K`: the nodes asked for, each with its body in the world if it has one.
pub struct BodiesOf<K: Kind> {
    requests: LocalFactory<K::Ports, Settings<K::Model>>,
    nodes: BTreeMap<String, Node<K>>,
}

/// One node of a kind: its ports, its settings, what it heard, and its body.
struct Node<K: Kind> {
    ports: K::Ports,
    settings: Settings<K::Model>,
    heard: K::Heard,
    /// Where its mounts are, as its settings say when they arrive: those given, or one at its
    /// centre of mass.
    places: Vec<Mount>,
    /// How large it is drawn, as its settings say when they arrive.
    size: f64,
    /// Its body in the world, and what its model remembers. None while its settings cannot be a
    /// body, and once its motion stopped being a number.
    made: Option<(Handle, K::Memory)>,
    paused: bool,
    /// It hangs where it started, as its settings say, and has not been driven since.
    hangs: bool,
}

/// The bodies of one kind, whichever kind it is: what the world's step does with them.
pub trait Bodies {
    /// Do what was asked of the nodes since the last step.
    fn serve(&mut self, world: &mut World, runtime: &Runtime);
    /// Take what each node heard, and push each running body as its model asks.
    fn drive(&mut self, world: &mut World, runtime: &Runtime);
    /// Send how each running body moves, and add every body to `listed`. A body whose motion,
    /// or a mount's, stopped being a number is taken out of the world instead.
    fn send(&mut self, world: &mut World, runtime: &Runtime, listed: &mut Vec<wire::Body>);
}

impl<K: Kind> BodiesOf<K> {
    /// Offer the kind on `runtime`.
    pub fn offer(runtime: &Runtime) -> triq::Result<Self> {
        Ok(Self { requests: runtime.local_factory(K::NAME)?, nodes: BTreeMap::new() })
    }
}

impl<K: Kind> Bodies for BodiesOf<K> {
    fn serve(&mut self, world: &mut World, runtime: &Runtime) {
        while let Some(request) = self.requests.try_next() {
            match request {
                Local::Spawn { name, params, ports } => {
                    let settings = params.clone();
                    let heard = K::Heard::default();
                    let mut node = Node {
                        ports,
                        settings,
                        heard,
                        places: Vec::new(),
                        size: 0.0,
                        made: None,
                        paused: false,
                        hangs: false,
                    };
                    if let Err(problem) = node.settle(params, world) {
                        let _ = runtime.report(&name, &problem);
                    }
                    self.nodes.insert(name, node);
                }
                Local::Params { name, params } => {
                    let Some(node) = self.nodes.get_mut(&name) else { continue };
                    if let Err(problem) = node.settle(params, world) {
                        let _ = runtime.report(&name, &format!("{problem}: the settings before are kept"));
                    }
                }
                Local::Pause { name } => {
                    if let Some(node) = self.nodes.get_mut(&name) {
                        node.pause(true, world);
                    }
                }
                Local::Resume { name } => {
                    if let Some(node) = self.nodes.get_mut(&name) {
                        node.pause(false, world);
                    }
                }
                // Dropping the node's ports is what ends it.
                Local::Remove { name } => {
                    if let Some((handle, _)) = self.nodes.remove(&name).and_then(|node| node.made) {
                        world.remove(handle);
                    }
                }
            }
        }
    }

    fn drive(&mut self, world: &mut World, runtime: &Runtime) {
        let step = world.steps();
        for (name, node) in &mut self.nodes {
            // A paused body still listens, so that what it hears is as old as it is when it resumes.
            if let Err(error) = K::hear(&node.ports, &mut node.heard, step) {
                let _ = runtime.report(name, &error.to_string());
            }
            let Some((handle, memory)) = node.made.as_mut().filter(|_| !node.paused) else { continue };
            let Some(motion) = world.motion(*handle) else { continue };
            let now = Now::new(step, node.settings.timeout, world.dt());
            // A body that hangs is let go when it is first driven.
            if node.hangs && K::told(&node.heard, now) {
                node.hangs = false;
                world.hang(*handle, false);
            }
            let actuation = K::drive(&node.settings.model, memory, &node.heard, now, &motion, world.dt());
            world.actuate(*handle, &actuation);
        }
    }

    fn send(&mut self, world: &mut World, runtime: &Runtime, listed: &mut Vec<wire::Body>) {
        let time = world.time();
        for (name, node) in &mut self.nodes {
            let Some(handle) = node.made.as_ref().map(|(handle, _)| *handle) else { continue };
            let (Some(motion), Some(mounts)) = (world.motion(handle), mounted(&node.places, world, handle, time))
            else {
                node.take_out(name, world, runtime);
                continue;
            };
            let state = on_the_wire(&motion, time);
            if !is_a_number(&state) || !mounts.mount.iter().all(is_a_number) {
                node.take_out(name, world, runtime);
                continue;
            }
            listed.push(wire::Body::new(name, K::SHAPE, node.size as f32, state.position, state.attitude));
            if node.paused {
                continue;
            }
            let (state_output, mounts_output) = K::outputs(&node.ports);
            let sent = state_output.send(state).and_then(|_| mounts_output.send(mounts));
            if let Err(error) = sent {
                let _ = runtime.report(name, &error.to_string());
            }
        }
    }
}

impl<K: Kind> Node<K> {
    /// Take `settings`, or say why they cannot be taken and keep those it has.
    ///
    /// A node with no body has one made at its start. A new start puts it there, moving as its
    /// kind starts it, with its model's memory as it starts, and a start its kind cannot make is
    /// refused. New settings for the model alone make it again where it is, moving as it is, with
    /// what its model remembered that still fits: how it would start is not asked.
    fn settle(&mut self, settings: Settings<K::Model>, world: &mut World) -> Result<(), String> {
        settings.check()?;
        let (blueprint, memory) = K::make(&settings.model)?;
        let asked = |settings: &Settings<K::Model>| (settings.position, settings.yaw, settings.speed);
        let new_start = asked(&settings) != asked(&self.settings);
        let remodelled = settings.model != self.settings.model;
        match &mut self.made {
            None => {
                let (start, memory) = K::start(&settings, memory)?;
                let handle = world.add(&blueprint, start);
                world.pause(handle, self.paused);
                self.made = Some((handle, memory));
                self.hangs = settings.hangs;
            }
            Some((handle, remembered)) if new_start => {
                // Asked before anything changes, so that a start that cannot be made changes nothing.
                let (start, memory) = K::start(&settings, memory)?;
                if remodelled {
                    world.remake(*handle, &blueprint);
                }
                world.place(*handle, start);
                *remembered = memory;
                self.hangs = settings.hangs;
            }
            Some((handle, remembered)) => {
                if remodelled {
                    world.remake(*handle, &blueprint);
                    *remembered = K::carry(remembered, memory);
                }
            }
        }
        // It hangs from a start, if its settings say so, and never once they say it does not.
        self.hangs &= settings.hangs;
        if let Some((handle, _)) = &self.made {
            world.hang(*handle, self.hangs);
        }
        self.places = settings.mounts();
        self.size = K::size(&settings.model, &blueprint);
        self.settings = settings;
        Ok(())
    }

    /// Take its body out of the world, as its motion stopped being a number, and say so.
    fn take_out(&mut self, name: &str, world: &mut World, runtime: &Runtime) {
        if let Some((handle, _)) = self.made.take() {
            world.remove(handle);
        }
        let _ = runtime.report(name, "its motion stopped being a number, and it was taken out of the world");
    }

    fn pause(&mut self, paused: bool, world: &mut World) {
        self.paused = paused;
        if let Some((handle, _)) = &self.made {
            world.pause(*handle, paused);
        }
    }
}

/// How each of `places` on `body` moves, as the message, at `time`.
fn mounted(places: &[Mount], world: &World, body: Handle, time: f64) -> Option<Mounts> {
    let mut mounts = Mounts { count: places.len().min(MOUNTS) as u32, ..Mounts::default() };
    for (sent, place) in mounts.mount.iter_mut().zip(places) {
        *sent = on_the_wire(&world.mount(body, place)?, time);
    }
    Some(mounts)
}

/// Whether every part of `sent` but its time is a number.
fn is_a_number(sent: &wire::Motion) -> bool {
    let parts = [sent.position, sent.velocity, sent.rates, sent.specific_force];
    parts.iter().flatten().chain(&sent.attitude).all(|part| part.is_finite())
}

/// `motion` as a message, at `time`.
fn on_the_wire(motion: &Motion, time: f64) -> wire::Motion {
    wire::Motion {
        time,
        position: motion.position.to_array(),
        velocity: motion.velocity.to_array(),
        attitude: motion.attitude.to_array(),
        rates: motion.rates.to_array(),
        specific_force: motion.specific_force.to_array(),
    }
}
