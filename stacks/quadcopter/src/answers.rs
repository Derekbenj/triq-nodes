//! Who a world in step waits for: the nodes of every quadcopter that answer its steps.
//!
//! A world that steps as fast as it can must not get ahead of what flies its bodies: a stack that
//! has not answered a step flies the next on what it knew before, and an estimator sent IMU
//! readings faster than it takes them loses some. So after each step the world waits until every
//! node that answers has answered it: each manager's trajectory, each follower's command, each
//! cascade's wrench and each estimator's status, all of the step's time ([`Answers`]). Which nodes
//! those are is found in the runtime's inventory, by kind, when the answers are made and whenever
//! the runtime changes.
//!
//! A node answers as often as it has shown: the time between its last two answers. One that has
//! not answered for [`PATIENCE`] has gone quiet, as a cascade does when its quadcopter has landed,
//! and is not waited for until it has answered twice again ([`Awaited`]).
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_controllers::{CASCADE, TRAJECTORY_FOLLOWER};
use triq_algorithm_estimators::{GPS_HEIGHT, ROSCOPTER};
use triq_algorithm_path_managers::MANAGER;
use triq_message_types::{ControlCommand, EstimatorStatus, Trajectory, Wrench};
use triq_physics_rapier::Answer;

/// How long of the wall clock a world in step waits for a node that answered before, and then
/// goes on without it: a busy machine may leave a thread unscheduled for some hundreds of
/// milliseconds, and two seconds is several times that.
pub const PATIENCE: Duration = Duration::from_secs(2);

/// The node the answers are heard by.
pub const ANSWERS: &str = "answers";

/// How often the answers look whether the runtime has changed, for nodes to hear.
const GLANCE: Duration = Duration::from_millis(100);

/// Whoever answers the world's steps, by what was heard of each: with no runtime.
#[derive(Debug, Clone, Default)]
pub struct Awaited {
    sources: BTreeMap<String, Source>,
    gave_up: u64,
}

#[derive(Debug, Clone, Copy)]
struct Source {
    /// The time of its newest answer, and how long after the one before that was: how often it
    /// answers, once it has answered twice.
    last: f64,
    every: Option<f64>,
    /// It did not answer for [`PATIENCE`].
    quiet: bool,
}

impl Source {
    /// It answers, and as often as is known.
    fn answers(&self) -> bool {
        !self.quiet && self.every.is_some()
    }

    /// It answers, and an answer of the step of `time` is due and has not come.
    fn late(&self, time: f64) -> bool {
        !self.quiet && self.every.is_some_and(|every| self.last + every <= time + every * 1e-6)
    }
}

impl Awaited {
    /// `source` has answered, with something of `time`. An answer older than its last changes
    /// nothing.
    pub fn heard(&mut self, source: &str, time: f64) {
        match self.sources.get_mut(source) {
            None => {
                self.sources.insert(source.to_owned(), Source { last: time, every: None, quiet: false });
            }
            Some(known) if time > known.last => {
                // One that had gone quiet is as one heard for the first time.
                known.every = if known.quiet { None } else { Some(time - known.last) };
                (known.last, known.quiet) = (time, false);
            }
            Some(_) => {}
        }
    }

    /// What to tell a world that has taken the step of `time` and waited `waited` for it to be
    /// answered: to wait, while an answer is due and its node has not yet tried its patience; to
    /// go; or that no one answers.
    pub fn answer(&mut self, time: f64, waited: Duration) -> Answer {
        if self.sources.values().any(|source| source.late(time)) {
            if waited < PATIENCE {
                return Answer::Wait;
            }
            for source in self.sources.values_mut().filter(|source| source.late(time)) {
                source.quiet = true;
                self.gave_up += 1;
            }
        }
        if self.sources.values().any(Source::answers) { Answer::Go } else { Answer::NoOne }
    }

    /// How many times a node was no longer waited for.
    pub fn gave_up(&self) -> u64 {
        self.gave_up
    }
}

#[derive(Ports)]
struct AnswersPorts {
    trajectory: Input<Trajectory>,
    command: Input<ControlCommand>,
    wrench: Input<Wrench>,
    status: Input<EstimatorStatus>,
}

/// The output a node of `kind` answers a step with, if it is one that does.
fn answers_with(kind: &str) -> Option<&'static str> {
    match kind {
        MANAGER => Some("trajectory"),
        TRAJECTORY_FOLLOWER => Some("command"),
        CASCADE => Some("wrench"),
        ROSCOPTER | GPS_HEIGHT => Some("status"),
        _ => None,
    }
}

/// The answers to the world's steps, heard on `runtime` by a node of the program's own.
pub struct Answers<'r> {
    runtime: &'r Runtime,
    ports: AnswersPorts,
    awaited: Awaited,
    /// The outputs it hears, the runtime's revision when it last looked for them, and when.
    hears: BTreeSet<String>,
    revision: Option<u64>,
    looked: Instant,
}

impl<'r> Answers<'r> {
    /// The node [`ANSWERS`] on `runtime`, hearing every node there that answers.
    pub fn new(runtime: &'r Runtime) -> triq::Result<Self> {
        let ports = runtime.attach(ANSWERS)?;
        let mut answers = Self {
            runtime,
            ports,
            awaited: Awaited::default(),
            hears: BTreeSet::new(),
            revision: None,
            looked: Instant::now(),
        };
        answers.look()?;
        Ok(answers)
    }

    /// What to tell the world of the step of `time`, which it has waited `waited` to have answered:
    /// for [`triq_physics_rapier::Physics::run_in_step`].
    pub fn answered(&mut self, time: f64, waited: Duration) -> triq::Result<Answer> {
        if self.looked.elapsed() >= GLANCE {
            self.look()?;
        }
        self.listen()?;
        Ok(self.awaited.answer(time, waited))
    }

    /// The outputs it hears, each as `node/output`.
    pub fn hears(&self) -> impl Iterator<Item = &str> {
        self.hears.iter().map(String::as_str)
    }

    /// How many times it stopped waiting for a node that had answered before.
    pub fn gave_up(&self) -> u64 {
        self.awaited.gave_up()
    }

    /// Hear every node that answers, if the runtime has changed since it last looked: one made
    /// since is connected, and one removed forgotten.
    fn look(&mut self) -> triq::Result {
        self.looked = Instant::now();
        let inventory = self.runtime.inventory();
        if self.revision == Some(inventory.revision) {
            return Ok(());
        }
        let answering = inventory.nodes.iter().filter_map(|node| Some((node, answers_with(&node.kind)?)));
        let found: BTreeMap<String, &str> =
            answering.map(|(node, output)| (format!("{}/{output}", node.name), output)).collect();
        self.hears.retain(|output| found.contains_key(output));
        for (output, port) in found {
            if !self.hears.contains(&output) {
                self.runtime.connect(&output, &format!("{ANSWERS}/{port}"))?;
                self.hears.insert(output);
            }
        }
        // Its own connections moved the revision on.
        self.revision = Some(self.runtime.inventory().revision);
        Ok(())
    }

    fn listen(&mut self) -> triq::Result {
        // `runtime/alpha.cascade/wrench` is the output `alpha.cascade/wrench`.
        fn output(source: &str) -> &str {
            source.split_once('/').map_or(source, |(_, output)| output)
        }
        while let Some(trajectory) = self.ports.trajectory.recv()? {
            self.awaited.heard(output(trajectory.source()), trajectory.time);
        }
        while let Some(command) = self.ports.command.recv()? {
            self.awaited.heard(output(command.source()), command.time);
        }
        while let Some(wrench) = self.ports.wrench.recv()? {
            self.awaited.heard(output(wrench.source()), wrench.time);
        }
        while let Some(status) = self.ports.status.recv()? {
            self.awaited.heard(output(status.source()), status.time);
        }
        Ok(())
    }
}
