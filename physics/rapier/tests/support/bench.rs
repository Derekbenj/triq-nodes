//! What the tests over triq share: a node the test holds, that drives bodies and hears them, and
//! ways to wait with a deadline. Included with `#[path]`; each test uses some of it.
#![allow(dead_code)]
use serde_json::Value;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{Inventory, NodeInfo};
use triq_message_types::{self as wire, Mounts};
use triq_physics_rapier::Physics;

/// A step of the default world, 400 a second.
pub const DT: f64 = 1.0 / 400.0;

/// A runtime name no other test process uses, with `tag` for the test within this one.
pub fn unique(tag: &str) -> String {
    format!("x{}{tag}", std::process::id())
}

/// The test's own node: it sends what bodies are driven by, and hears what they send.
#[derive(Ports)]
pub struct Bench {
    pub velocity: Output<wire::Velocity>,
    pub acceleration: Output<wire::Acceleration>,
    pub drive: Output<wire::Drive>,
    pub wrench: Output<wire::Wrench>,
    pub rotors: Output<wire::Rotors>,
    pub surfaces: Output<wire::Surfaces>,
    pub state: Input<wire::Motion>,
    pub mounts: Input<Mounts>,
    pub bodies: Input<[wire::Body], wire::World>,
}

impl Bench {
    /// The bench of `runtime`, hearing its world's list of bodies.
    pub fn new(runtime: &Runtime) -> triq::Result<Self> {
        let bench: Bench = runtime.attach("bench")?;
        runtime.connect("world/bodies", "bench/bodies")?;
        Ok(bench)
    }

    /// Everything that came on `state` since the last call, oldest first, with where it came from.
    pub fn states(&self) -> Vec<(String, wire::Motion)> {
        let mut heard = Vec::new();
        while let Ok(Some(sample)) = self.state.recv() {
            heard.push((sample.source().to_owned(), *sample));
        }
        heard
    }

    /// Everything that came on `mounts` since the last call, oldest first.
    pub fn mounts(&self) -> Vec<Mounts> {
        let mut heard = Vec::new();
        while let Ok(Some(sample)) = self.mounts.recv() {
            heard.push(*sample);
        }
        heard
    }

    /// Every list of bodies that came since the last call, oldest first, with its time.
    pub fn lists(&self) -> Vec<(f64, Vec<wire::Body>)> {
        let mut heard = Vec::new();
        while let Ok(Some(sample)) = self.bodies.recv() {
            heard.push((sample.header().time, sample.to_vec()));
        }
        heard
    }
}

/// Hear `node`'s `state` and `mounts` on the bench.
pub fn listen(runtime: &Runtime, node: &str) -> triq::Result {
    runtime.connect(&format!("{node}/state"), "bench/state")?;
    runtime.connect(&format!("{node}/mounts"), "bench/mounts")
}

/// Step the world until `done` says so. False if five seconds of the wall clock pass first.
pub fn step_until(physics: &mut Physics, mut done: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        physics.step().expect("the world steps");
        if done() {
            return true;
        }
        std::thread::sleep(Duration::from_micros(200));
    }
    false
}

/// Step the world once, and wait for the state of the one body the bench hears.
pub fn next_state(physics: &mut Physics, bench: &Bench) -> wire::Motion {
    physics.step().expect("the world steps");
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(state) = bench.state.recv().expect("the bench hears") {
            return *state;
        }
        assert!(Instant::now() < deadline, "no state within five seconds of a step");
        std::thread::sleep(Duration::from_micros(200));
    }
}

/// Wait for the mounts the bench hears next, sent with a state it has heard.
pub fn next_mounts(bench: &Bench) -> Mounts {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(mounts) = bench.mounts.recv().expect("the bench hears") {
            return *mounts;
        }
        assert!(Instant::now() < deadline, "no mounts within five seconds");
        std::thread::sleep(Duration::from_micros(200));
    }
}

/// Step the world once, and wait for the list of bodies that step sends.
pub fn next_list(physics: &mut Physics, bench: &Bench) -> (f64, Vec<wire::Body>) {
    physics.step().expect("the world steps");
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(list) = bench.bodies.recv().expect("the bench hears") {
            return (list.header().time, list.to_vec());
        }
        assert!(Instant::now() < deadline, "no list within five seconds of a step");
        std::thread::sleep(Duration::from_micros(200));
    }
}

/// The body called `name` in `list`.
pub fn listed<'a>(list: &'a [wire::Body], name: &str) -> Option<&'a wire::Body> {
    list.iter().find(|body| body.name() == name)
}

/// What the runtime says of `node`, if there is such a node.
pub fn node(runtime: &Runtime, name: &str) -> Option<NodeInfo> {
    runtime.inventory().nodes.into_iter().find(|node| node.name == name)
}

/// The kinds `inventory` offers.
pub fn kinds(inventory: &Inventory) -> Vec<String> {
    inventory.factories.iter().map(|factory| factory.kind.clone()).collect()
}

/// The last problem the runtime has for `node`.
pub fn problem(runtime: &Runtime, name: &str) -> Option<String> {
    node(runtime, name).and_then(|node| node.last_error)
}

/// The settings `node` was last given, as the runtime shows them.
pub fn settings(runtime: &Runtime, name: &str) -> Option<Value> {
    node(runtime, name).map(|node| node.params)
}
