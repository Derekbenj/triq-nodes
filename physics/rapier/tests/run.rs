//! A world that steps itself on the wall clock, until its runtime is asked to stop. This is the
//! one test here that waits on the wall clock: it is about the wall clock. What it asks holds
//! however busy the machine is: when the world was late, it is told so by the times its lists
//! were sent. When the world catches up is `tests/pacing.rs`'s, with no clock.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use triq::prelude::*;
use triq_message_types as wire;
use triq_physics_rapier::{CATCH_UP, WorldSettings, offer};

/// The time of each list of bodies heard, and when it was sent, in seconds since 1970.
type Seen = Arc<Mutex<Vec<(f64, f64)>>>;

/// A node, on a thread of its own, that notes every list of bodies as it comes.
struct Recorder {
    seen: Seen,
}

#[derive(Ports)]
struct RecorderPorts {
    bodies: Input<[wire::Body], wire::World>,
}

impl Node for Recorder {
    type Ports = RecorderPorts;
    type Params = ();
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self { seen: Seen::default() })
    }
    fn run(&mut self, ports: &mut RecorderPorts) -> triq::Result {
        while let Some(list) = ports.bodies.recv()? {
            let sent = list.stamp().sent_ns as f64 * 1e-9;
            self.seen.lock().map_err(|_| Error::Other("poisoned".into()))?.push((list.header().time, sent));
        }
        Ok(())
    }
}

/// Seconds since 1970, as a list's stamp counts them.
fn now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |since| since.as_secs_f64())
}

#[test]
fn run_is_never_ahead_of_the_wall_clock_falls_behind_only_when_it_is_kept_waiting_and_ends_when_asked() -> triq::Result
{
    let name = unique("run");
    let runtime = Runtime::new(&name)?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let seen = Seen::default();
    let noted = seen.clone();
    runtime.register_with("recorder", move |_, ()| Ok(Recorder { seen: noted.clone() }))?;
    runtime.spawn_kind("recorder", "recorder", Placement::Dedicated, json!(null))?;
    runtime.connect("world/bodies", "recorder/bodies")?;
    // Another program asks this one to stop, a second from now.
    let stopper = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_secs(1));
        triq::Remote::open(&name).and_then(|remote| remote.shutdown())
    });
    let started = now();
    physics.run()?;
    let wall = now() - started;
    stopper.join().expect("the stopper ends")?;
    assert!(wall >= 1.0, "it ended after {wall} s, before it was asked to");

    let seen = seen.lock().expect("the recorder's notes").clone();
    assert!(!seen.is_empty());
    // A step is taken once the wall clock has reached the world's time after it: no list is
    // sent before its time, and the world is not ahead when it ends.
    for (time, sent) in &seen {
        assert!(*time <= sent - started, "a list at {time} s was sent at {} s", sent - started);
    }
    let world = physics.time();
    assert!(world <= wall, "the world is at {world} s after {wall} s");

    // Behind, it is no more than the catch-up and a step, unless it was kept waiting: by the
    // machine, between two lists, or before the first or after the last. A step that is more than
    // the catch-up late lets go of how late it is: at most the wait before it, and the catch-up
    // it was already behind. Where the recorder itself was kept waiting and missed lists, one wait
    // it saw may hold several of those, one for each catch-up's length of it and one more: so
    // each wait of more than 10 ms may have let twice its length and the catch-up go.
    let sent: Vec<f64> = seen.iter().map(|(_, sent)| sent - started).collect();
    let mut waits: Vec<f64> = sent.windows(2).map(|pair| pair[1] - pair[0]).collect();
    waits.extend([sent[0], wall - sent[sent.len() - 1]]);
    let catch_up = CATCH_UP.as_secs_f64();
    let kept_waiting: f64 =
        waits.iter().filter(|wait| **wait > 0.01).fold(0.0, |kept, wait| kept + 2.0 * wait + catch_up);
    let behind = wall - world;
    assert!(behind <= catch_up + DT + 0.01 + kept_waiting, "{behind} s behind, kept waiting {kept_waiting} s");
    Ok(())
}

/// Run a world of `speed` for `seconds` of the wall clock, another program doing `meanwhile` to
/// its runtime `after` seconds in: the world's time at the end, and the wall clock's.
fn run_at(tag: &str, speed: f64, seconds: f64, after: f64, meanwhile: fn(&triq::Remote) -> triq::Result) -> (f64, f64) {
    let name = unique(tag);
    let runtime = Runtime::new(&name).expect("a runtime");
    let mut physics = offer(&runtime, WorldSettings { speed, ..WorldSettings::default() }).expect("a world");
    let other = std::thread::spawn(move || -> triq::Result {
        let remote = triq::Remote::open(&name)?;
        std::thread::sleep(Duration::from_secs_f64(after));
        meanwhile(&remote)?;
        std::thread::sleep(Duration::from_secs_f64(seconds - after));
        remote.shutdown()
    });
    let started = now();
    physics.run().expect("it runs");
    let wall = now() - started;
    other.join().expect("the other program ends").expect("and did what it meant to");
    (physics.time(), wall)
}

#[test]
fn at_four_times_the_wall_clocks_pace_the_world_is_never_ahead_of_four_times_the_wall_clock() {
    // A second of the wall clock is four of the world's: no more, and no less than half of them
    // unless the machine kept the world waiting for half the second.
    let (world, wall) = run_at("fast", 4.0, 1.0, 0.5, |_| Ok(()));
    assert!(world <= 4.0 * wall + DT, "the world is at {world} s after {wall} s");
    assert!(world >= 2.0, "the world is at {world} s after {wall} s");
}

#[test]
fn a_change_made_on_its_runtime_has_a_fast_world_at_the_wall_clocks_pace_for_a_while() {
    // At eight times the wall clock's pace for a second and a half, 12 s of the world's time. A
    // body made by another program half a second in has its attention from then: 4 s of the
    // world's time before, and a second at the wall clock's pace after, 5 s, and what it went on
    // at eight times the pace before it looked, a tenth of a second at the most.
    let spawn = |remote: &triq::Remote| remote.spawn("single_integrator", "ball", Placement::Dedicated, json!({}));
    let (world, wall) = run_at("attend", 8.0, 1.5, 0.5, spawn);
    assert!(world < 7.0 && world > 2.5, "the world is at {world} s after {wall} s");
    // Left alone it keeps its pace.
    let (alone, wall) = run_at("alone", 8.0, 1.5, 0.5, |_| Ok(()));
    assert!(alone > 8.0, "the world is at {alone} s after {wall} s");
}
