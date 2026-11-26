//! The program's world in step with its quadcopters: it takes its next step when every stack and
//! estimator that answers has answered the last, so nothing falls behind however fast it goes;
//! and it goes at the wall clock's pace for a while when a person changes something.
//!
//! This waits on the wall clock, as it is about the wall clock: what it asks of it is loose.
#[path = "support/bench.rs"]
mod bench;

use bench::unique;
use serde_json::json;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::phases::{FLYING, HOLDING, TAKEOFF_HOLDING, TAKING_OFF};
use triq_message_types::{Motion, Navigation};
use triq_physics_rapier::{ATTENTION, WorldSettings};
use triq_stack_quadcopter::{Answers, QUADCOPTER, Quadcopter, offer, runtime};

/// The phases a quadcopter's manager went through, and its body's newest state.
#[derive(Default)]
struct Seen {
    phases: Vec<(u32, i32)>,
    state: Option<Motion>,
    /// The world's time when it first held at its waypoint.
    held: Option<f64>,
}

struct Recorder {
    seen: Arc<Mutex<Seen>>,
}

#[derive(Ports)]
struct RecorderPorts {
    navigation: Input<Navigation>,
    state: Input<Motion>,
}

impl Node for Recorder {
    type Ports = RecorderPorts;
    type Params = ();
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self { seen: Arc::default() })
    }
    fn run(&mut self, ports: &mut RecorderPorts) -> triq::Result {
        let mut seen = self.seen.lock().map_err(|_| Error::Other("poisoned".into()))?;
        while let Some(navigation) = ports.navigation.recv()? {
            let phase = (navigation.phase, navigation.waypoint);
            if seen.phases.last() != Some(&phase) {
                seen.phases.push(phase);
            }
            if phase == (HOLDING, 0) {
                seen.held.get_or_insert(navigation.time);
            }
        }
        if let Some(state) = ports.state.latest()? {
            seen.state = Some(*state);
        }
        Ok(())
    }
}

#[test]
fn in_step_a_quadcopter_flies_its_mission_far_faster_than_the_wall_clock_and_nothing_falls_behind() -> triq::Result {
    let name = unique("instep");
    let runtime = runtime(&name)?;
    let mut world = offer(&runtime, WorldSettings::default())?;
    let seen = Arc::<Mutex<Seen>>::default();
    let noted = seen.clone();
    runtime.register_with("recorder", move |_, ()| Ok(Recorder { seen: noted.clone() }))?;
    runtime.spawn_kind("recorder", "recorder", Placement::Dedicated, json!(null))?;
    runtime.spawn_kind(QUADCOPTER, "alpha", Placement::Dedicated, json!(null))?;
    runtime.connect("alpha.manager/navigation", "recorder/navigation")?;
    runtime.connect("alpha.body/state", "recorder/state")?;
    // Whoever answers the world is found when the answers are made, and whenever the runtime
    // changes: alpha's manager, follower, cascade and estimator.
    let mut answers = Answers::new(&runtime)?;
    let hears: Vec<&str> = answers.hears().collect();
    assert_eq!(
        hears,
        ["alpha.cascade/wrench", "alpha.estimator/status", "alpha.follower/command", "alpha.manager/trajectory"]
    );
    // A person gives it a mission half a second in, as the README does, from another program.
    let least = Quadcopter::default().manager_on_estimate().map_err(Error::Mismatch)?.min_height;
    let waypoint = [5.0, 3.0, -least];
    let other = std::thread::spawn(move || -> triq::Result {
        std::thread::sleep(Duration::from_millis(500));
        triq::Remote::open(&name)?.change_params("alpha.planner", json!({ "waypoints": [{ "position": waypoint }] }))
    });
    // The world goes in step until the quadcopter has held at its waypoint for five seconds of
    // its time, or, if it never does, ten minutes.
    let started = Instant::now();
    let mut paced: Vec<(f64, f64)> = Vec::new();
    let done = seen.clone();
    world.run_in_step(|time, waited| {
        paced.push((started.elapsed().as_secs_f64(), time));
        let held = done.lock().map_err(|_| Error::Other("poisoned".into()))?.held;
        if held.is_some_and(|held| time >= held + 5.0) || time >= 600.0 {
            runtime.shutdown();
        }
        answers.answered(time, waited)
    })?;
    other.join().expect("the other program ends")?;
    let seen = seen.lock().expect("the recorder's notes");
    assert_eq!(seen.phases, [(TAKING_OFF, -1), (TAKEOFF_HOLDING, -1), (FLYING, 0), (HOLDING, 0)]);
    // It is where its sensors put it: within the receiver's error across, and as high as asked
    // give or take how far its estimate's height has moved.
    let state = seen.state.expect("its body's state");
    let off = state.position.iter().zip(waypoint).map(|(at, to)| (at - to).powi(2)).sum::<f64>().sqrt();
    assert!(off < 7.5, "{state:?}");
    // While the change had its attention, five seconds from at most a tenth of a second after it,
    // the world kept the wall clock's pace; after, it went far faster.
    let pace = |from: f64, to: f64| {
        let within: Vec<&(f64, f64)> = paced.iter().filter(|(wall, _)| (from..to).contains(wall)).collect();
        let (first, last) = (within[0], within[within.len() - 1]);
        (last.1 - first.1) / (last.0 - first.0)
    };
    let attention = ATTENTION.as_secs_f64();
    let heeded = pace(0.7, 0.5 + attention);
    assert!(heeded > 0.5 && heeded < 1.05, "with its attention it went at {heeded} times the wall clock's pace");
    let (ended, _) = paced[paced.len() - 1];
    assert!(ended > 0.7 + attention + 0.5, "it ended {ended} s in, before it went on in step");
    let after = pace(0.7 + attention, ended);
    assert!(after > 3.0, "in step it went at {after} times the wall clock's pace");
    println!("with its attention it went at {heeded:.2} times the wall clock's pace, and then at {after:.1} times");
    // Nothing fell behind: the world gave up waiting on no one, the estimator lost no reading of
    // its IMU's and said nothing, and no node of the stack lost what it hears.
    assert_eq!(answers.gave_up(), 0);
    for node in runtime.inventory().nodes.iter().filter(|node| node.name.starts_with("alpha.")) {
        assert_eq!((node.errors, &node.last_error), (0, &None), "{}", node.name);
        for input in &node.inputs {
            for source in &input.sources {
                assert_eq!(source.lost, 0, "{}/{} from {}", node.name, input.port.name, source.output);
            }
        }
    }
    Ok(())
}
