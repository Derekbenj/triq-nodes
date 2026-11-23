//! A world that steps itself on the wall clock, until its runtime is asked to stop. This is the
//! one test here that waits on the wall clock: it is about the wall clock.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use triq::prelude::*;
use triq_physics_rapier::{WorldSettings, offer};

#[test]
fn run_keeps_the_worlds_time_to_the_wall_clock_until_the_runtime_stops() -> triq::Result {
    let name = unique("run");
    let runtime = Runtime::new(&name)?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    // Another program asks this one to stop, a second from now.
    let stopper = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_secs(1));
        triq::Remote::open(&name).and_then(|remote| remote.shutdown())
    });
    let since_epoch = || SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |since| since.as_secs_f64());
    let (started, started_since_epoch) = (Instant::now(), since_epoch());
    physics.run()?;
    let wall = started.elapsed().as_secs_f64();
    stopper.join().expect("the stopper ends")?;
    // It ends soon after it is asked to.
    assert!((1.0..1.5).contains(&wall), "it ran for {wall} s");
    // Each step is taken once the wall clock has reached the world's time, so the world is never
    // ahead. Behind, it catches up to a tenth of a second at once; and it may be a step short of
    // the moment it stopped.
    let world = physics.time();
    assert!(world <= wall, "the world is at {world} s after {wall} s");
    assert!(world >= wall - 0.1 - DT, "the world is at {world} s after {wall} s");
    // Nor was it ahead, by the wall clock, when it sent each of its last lists of bodies.
    let mut heard = 0;
    while let Some(list) = bench.bodies.recv()? {
        let sent = list.stamp().sent_ns as f64 * 1e-9 - started_since_epoch;
        assert!(list.header().time <= sent, "a list at {} s was sent at {sent} s", list.header().time);
        heard += 1;
    }
    assert!(heard > 0);
    Ok(())
}
