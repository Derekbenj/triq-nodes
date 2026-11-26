//! What the tests over triq share: a node the test holds, which hears the quadcopters it is told
//! to and the world's list of bodies, a world the test steps, and waits with deadlines. Included
//! with `#[path]`; each test uses some of it.
//!
//! Each step waits for every quadcopter that answered the step before: its cascade's wrench, and
//! on its estimate its estimator's status, which it sends for every IMU reading from the first,
//! so that a world stepped by a test does not run ahead of the IMU's readings and lose them.
#![allow(dead_code)]
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};
use triq::NodeInfo;
use triq::prelude::*;
use triq_message_types::{self as wire, EstimatorStatus, Navigation};
use triq_physics_rapier::{Physics, WorldSettings};

/// A runtime name no other test process uses, with `tag` for the test within this one.
pub fn unique(tag: &str) -> String {
    format!("x{}{tag}", std::process::id())
}

/// How long a quadcopter's stack may take to answer one state of its body before it counts as
/// quiet. Idle, it answers in a tenth of a millisecond; a busy machine may leave a thread
/// unscheduled for some hundreds of milliseconds, and two seconds is several times that.
pub const ANSWER: Duration = Duration::from_secs(2);

/// How long a flight may take on the wall clock, whatever its world time: idle, a minute of
/// world time takes a few seconds, and each step waits at most `ANSWER`.
pub const FLIGHT: Duration = Duration::from_secs(300);

/// The test's own node.
#[derive(Ports)]
pub struct Bench {
    pub state: Input<wire::Motion>,
    pub wrench: Input<wire::Wrench>,
    pub navigation: Input<Navigation>,
    pub bodies: Input<[wire::Body], wire::World>,
    pub estimate: Input<wire::Motion>,
    pub status: Input<EstimatorStatus>,
}

/// What the bench has heard of each quadcopter, by its name, and the world's newest list.
#[derive(Debug, Default)]
pub struct Heard {
    /// Each body's newest state, and its first.
    pub state: BTreeMap<String, wire::Motion>,
    pub first: BTreeMap<String, wire::Motion>,
    /// The time of each cascade's newest wrench.
    pub wrench: BTreeMap<String, f64>,
    /// Each manager's newest navigation, and the phases it went through, with their waypoints.
    pub navigation: BTreeMap<String, Navigation>,
    pub phases: BTreeMap<String, Vec<(u32, i32)>>,
    /// When each body touched down, and how fast it was going down as it came. It has touched
    /// down when its centre comes within a millimetre of where it rests, from 2 mm or more above
    /// it, and was going down as fast as it was when it was last 2 mm or more above it: two steps
    /// or more before it touched, at the speeds of a landing. rapier stops a body within the step
    /// it touches in, or over two, so its speed is no sign of having touched.
    pub touchdowns: BTreeMap<String, Vec<(f64, f64)>>,
    /// For each body 2 mm or more above where it rests, how fast it was going down then.
    aloft: BTreeMap<String, f64>,
    pub bodies: Vec<wire::Body>,
    /// Each estimator's newest estimate, its first, and its newest status.
    pub estimate: BTreeMap<String, wire::Motion>,
    pub began: BTreeMap<String, wire::Motion>,
    pub status: BTreeMap<String, EstimatorStatus>,
}

/// A world on the test's runtime, stepped by the test, and the bench that hears it.
pub struct Test<'r> {
    pub runtime: &'r Runtime,
    pub world: Physics<'r>,
    bench: Bench,
    pub heard: Heard,
    /// The quadcopters whose cascade answered the last step: the next step waits for them.
    answering: BTreeSet<String>,
    /// The quadcopters whose estimator answered the last step: the next step waits for them too.
    estimating: BTreeSet<String>,
}

/// The quadcopter a sample came from: `runtime/alpha.cascade/wrench` is from `alpha`, and
/// `runtime/d.e.cascade/wrench` from `d.e`.
fn quadcopter(source: &str) -> String {
    let node = source.split('/').nth(1).unwrap_or_default();
    node.rsplit_once('.').map_or(node, |(quadcopter, _)| quadcopter).to_owned()
}

/// How far below the world's origin a quadcopter's centre rests on the ground: half its height.
fn resting() -> f64 {
    -triq_stack_quadcopter::Quadcopter::default().body.model.size[2] / 2.0
}

impl<'r> Test<'r> {
    /// The library's own `offer` on `runtime`, at the world's default rate.
    pub fn new(runtime: &'r Runtime) -> triq::Result<Self> {
        let world = triq_stack_quadcopter::offer(runtime, WorldSettings::default())?;
        let bench: Bench = runtime.attach("bench")?;
        runtime.connect("world/bodies", "bench/bodies")?;
        let (answering, estimating) = (BTreeSet::new(), BTreeSet::new());
        Ok(Self { runtime, world, bench, heard: Heard::default(), answering, estimating })
    }

    /// A quadcopter called `name`, which the bench hears.
    pub fn spawn(&mut self, name: &str) -> triq::Result {
        let kind = triq_stack_quadcopter::QUADCOPTER_TRUTH;
        self.runtime.spawn_kind(kind, name, Placement::Dedicated, json!(null))?;
        self.runtime.connect(&format!("{name}.body/state"), "bench/state")?;
        self.runtime.connect(&format!("{name}.cascade/wrench"), "bench/wrench")?;
        self.runtime.connect(&format!("{name}.manager/navigation"), "bench/navigation")
    }

    /// A quadcopter on its estimate called `name`, which the bench hears, its estimator too.
    pub fn spawn_on_estimate(&mut self, name: &str) -> triq::Result {
        self.spawn_on_estimate_as(triq_stack_quadcopter::QUADCOPTER, name)
    }

    /// The same, of a kind of the test's own that flies on its estimate.
    pub fn spawn_on_estimate_as(&mut self, kind: &str, name: &str) -> triq::Result {
        self.runtime.spawn_kind(kind, name, Placement::Dedicated, json!(null))?;
        for (output, input) in [
            ("body/state", "state"),
            ("cascade/wrench", "wrench"),
            ("manager/navigation", "navigation"),
            ("estimator/estimate", "estimate"),
            ("estimator/status", "status"),
        ] {
            self.runtime.connect(&format!("{name}.{output}"), &format!("bench/{input}"))?;
        }
        Ok(())
    }

    /// Give `name` a mission, as `triq set <runtime>/<name>.planner` does, and wait until its
    /// manager has heard it. The planner sends once a second; ten seconds is nine sends missed.
    pub fn mission(&mut self, name: &str, waypoints: Value) -> triq::Result {
        let manager = format!("{name}.manager");
        let heard = taken(self.runtime, &manager, "mission");
        self.runtime.set_params(&format!("{name}.planner"), json!({ "waypoints": waypoints }))?;
        let deadline = Instant::now() + Duration::from_secs(10);
        while taken(self.runtime, &manager, "mission") == heard {
            assert!(Instant::now() < deadline, "{manager} heard no mission within ten seconds");
            std::thread::sleep(Duration::from_millis(5));
        }
        Ok(())
    }

    /// One step of the world, and then a wait until every quadcopter that answered the step
    /// before has answered this one, or until `ANSWER` has passed for it, when it has gone quiet.
    pub fn step(&mut self) -> triq::Result {
        self.world.step()?;
        let time = self.world.time();
        let deadline = Instant::now() + ANSWER;
        loop {
            self.listen()?;
            let late: BTreeSet<String> =
                self.answering.iter().filter(|name| self.heard.wrench[*name] < time).cloned().collect();
            let lagging: BTreeSet<String> =
                self.estimating.iter().filter(|name| self.heard.status[*name].time < time).cloned().collect();
            if (late.is_empty() && lagging.is_empty()) || Instant::now() > deadline {
                self.answering.retain(|name| !late.contains(name));
                self.estimating.retain(|name| !lagging.contains(name));
                break;
            }
            std::thread::sleep(Duration::from_micros(20));
        }
        for (name, sent) in &self.heard.wrench {
            if *sent == time {
                self.answering.insert(name.clone());
            }
        }
        for (name, status) in &self.heard.status {
            if status.time == time {
                self.estimating.insert(name.clone());
            }
        }
        Ok(())
    }

    /// Step until `done` says so: false if `seconds` of world time pass first, or `FLIGHT` of the
    /// wall clock.
    pub fn until(&mut self, seconds: f64, mut done: impl FnMut(&Heard) -> bool) -> triq::Result<bool> {
        let (limit, deadline) = (self.world.time() + seconds, Instant::now() + FLIGHT);
        while self.world.time() < limit && Instant::now() < deadline {
            self.step()?;
            if done(&self.heard) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Take everything the bench has heard since the last time.
    fn listen(&mut self) -> triq::Result {
        let (heard, resting) = (&mut self.heard, resting());
        while let Some(state) = self.bench.state.recv()? {
            let name = quadcopter(state.source());
            let down = state.position[2];
            if down <= resting - 0.002 {
                heard.aloft.insert(name.clone(), state.velocity[2]);
            } else if down >= resting - 0.001
                && let Some(sinking) = heard.aloft.remove(&name)
            {
                heard.touchdowns.entry(name.clone()).or_default().push((state.time, sinking));
            }
            heard.first.entry(name.clone()).or_insert(*state);
            heard.state.insert(name, *state);
        }
        while let Some(wrench) = self.bench.wrench.recv()? {
            heard.wrench.insert(quadcopter(wrench.source()), wrench.time);
        }
        while let Some(navigation) = self.bench.navigation.recv()? {
            let name = quadcopter(navigation.source());
            let phases = heard.phases.entry(name.clone()).or_default();
            if phases.last() != Some(&(navigation.phase, navigation.waypoint)) {
                phases.push((navigation.phase, navigation.waypoint));
            }
            heard.navigation.insert(name, *navigation);
        }
        if let Some(list) = self.bench.bodies.latest()? {
            heard.bodies = list.to_vec();
        }
        while let Some(estimate) = self.bench.estimate.recv()? {
            let name = quadcopter(estimate.source());
            heard.began.entry(name.clone()).or_insert(*estimate);
            heard.estimate.insert(name, *estimate);
        }
        while let Some(status) = self.bench.status.recv()? {
            heard.status.insert(quadcopter(status.source()), *status);
        }
        Ok(())
    }
}

impl Heard {
    /// How far `name`'s body is from `place`.
    pub fn off(&self, name: &str, place: [f64; 3]) -> f64 {
        let Some(state) = self.state.get(name) else { return f64::INFINITY };
        state.position.iter().zip(place).map(|(at, to)| (at - to).powi(2)).sum::<f64>().sqrt()
    }

    /// How far `name`'s estimate is from `place`, its height as its path manager takes it: less
    /// what its first estimate's was off by, where its body first was, which the manager is told,
    /// and of that what it has not let go of since, over the memory its group gives it.
    pub fn estimate_off(&self, name: &str, place: [f64; 3]) -> f64 {
        let (Some(estimate), Some(began), Some(first)) =
            (self.estimate.get(name), self.began.get(name), self.first.get(name))
        else {
            return f64::INFINITY;
        };
        let manager = triq_stack_quadcopter::Quadcopter::default().manager_on_estimate();
        let memory = manager.ok().and_then(|manager| manager.start_memory);
        let kept = memory.map_or(1.0, |memory| (-(estimate.time - began.time) / memory).exp());
        let low = (began.position[2] - first.position[2]) * kept;
        let [north, east, down] = estimate.position;
        [north, east, down - low].iter().zip(place).map(|(at, to)| (at - to).powi(2)).sum::<f64>().sqrt()
    }

    /// Whether `name`'s manager is in `phase` at `waypoint`.
    pub fn in_phase(&self, name: &str, phase: u32, waypoint: i32) -> bool {
        self.navigation.get(name).is_some_and(|n| n.phase == phase && n.waypoint == waypoint)
    }

    /// The body called `name` in the world's newest list.
    pub fn listed(&self, name: &str) -> Option<&wire::Body> {
        self.bodies.iter().find(|body| body.name() == name)
    }
}

/// How many samples `node` has taken on its input `port`.
pub fn taken(runtime: &Runtime, node: &str, port: &str) -> u64 {
    let inputs = runtime.inventory().nodes.into_iter().filter(|each| each.name == node).flat_map(|each| each.inputs);
    inputs.filter(|input| input.port.name == port).flat_map(|input| input.sources).map(|source| source.received).sum()
}

/// What the runtime says of `node`, if there is such a node.
pub fn node(runtime: &Runtime, name: &str) -> Option<NodeInfo> {
    runtime.inventory().nodes.into_iter().find(|node| node.name == name)
}

/// The nodes whose names begin with `prefix`.
pub fn named(runtime: &Runtime, prefix: &str) -> Vec<String> {
    runtime.inventory().nodes.into_iter().map(|node| node.name).filter(|name| name.starts_with(prefix)).collect()
}
