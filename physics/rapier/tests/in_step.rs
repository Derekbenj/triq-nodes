//! A world that steps itself in step with whatever answers it: it takes its next step when it is
//! told the last has been answered, however long that takes, and as fast as that is. While
//! something was lately changed on its runtime it goes no faster than the wall clock; nor while
//! it is told that no one answers, when there is nothing to be in step with.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_physics_rapier::{Answer, WorldSettings, offer};

#[test]
fn in_step_the_world_takes_its_next_step_when_the_last_is_answered_and_not_before() -> triq::Result {
    // Each step is answered the third time the world asks: it has asked three times for each of
    // the hundred steps it took before it was asked to stop, each time of the step it had taken
    // last, and has waited longer each time it asked again.
    let runtime = Runtime::new(&unique("answered"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let (mut asked, mut steps, mut last) = (0u32, 0u32, Duration::ZERO);
    physics.run_in_step(|time, waited| {
        asked += 1;
        assert!((time - f64::from(steps + 1) * DT).abs() < 1e-12, "asked of {time} s at step {steps}");
        if asked % 3 != 0 {
            assert!(asked % 3 == 1 || waited >= last, "it had waited {waited:?} after {last:?}");
            last = waited;
            return Ok(Answer::Wait);
        }
        steps += 1;
        if steps == 100 {
            runtime.shutdown();
        }
        Ok(Answer::Go)
    })?;
    assert_eq!((asked, steps), (300, 100));
    assert!((physics.time() - 100.0 * DT).abs() < 1e-12, "{}", physics.time());
    Ok(())
}

#[test]
fn in_step_answered_at_once_the_world_goes_far_faster_than_the_wall_clock() -> triq::Result {
    // Twenty thousand steps, fifty seconds of the world's time, answered at once: in a small part
    // of fifty seconds.
    let runtime = Runtime::new(&unique("free"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let (mut steps, started) = (0u32, Instant::now());
    physics.run_in_step(|_, _| {
        steps += 1;
        if steps == 20_000 {
            runtime.shutdown();
        }
        Ok(Answer::Go)
    })?;
    let wall = started.elapsed().as_secs_f64();
    assert!((physics.time() - 50.0).abs() < 1e-9, "{}", physics.time());
    assert!(wall < 12.5, "fifty seconds of the world took {wall} s");
    Ok(())
}

#[test]
fn in_step_a_change_made_on_its_runtime_has_the_world_at_the_wall_clocks_pace_for_a_while() -> triq::Result {
    // Answered at once, it goes as fast as it steps, until another program makes a body 0.3 s in.
    // It looks ten times a second: from half a second in to the end, at a second, the world's
    // time goes on as the wall clock's does, and no faster.
    let name = unique("heeded");
    let runtime = Runtime::new(&name)?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let other = std::thread::spawn(move || -> triq::Result {
        let remote = triq::Remote::open(&name)?;
        std::thread::sleep(Duration::from_millis(300));
        remote.spawn("single_integrator", "ball", Placement::Dedicated, json!({}))?;
        std::thread::sleep(Duration::from_millis(700));
        remote.shutdown()
    });
    let started = Instant::now();
    let mut seen: Vec<(f64, f64)> = Vec::new();
    physics.run_in_step(|time, _| {
        seen.push((started.elapsed().as_secs_f64(), time));
        Ok(Answer::Go)
    })?;
    other.join().expect("the other program ends")?;
    let before = seen.iter().rfind(|(wall, _)| *wall < 0.3).expect("it stepped before the change");
    assert!(before.1 > 4.0 * before.0, "before the change it was at {} s after {} s", before.1, before.0);
    let from = seen.iter().find(|(wall, _)| *wall >= 0.5).expect("it stepped after the change");
    let to = seen[seen.len() - 1];
    let (wall, world) = (to.0 - from.0, to.1 - from.1);
    assert!(wall > 0.3, "it ended {wall} s after half a second in");
    assert!(world <= wall + 2.0 * DT && world >= wall / 2.0, "in {wall} s the world went on {world} s");
    Ok(())
}

#[test]
fn in_step_with_no_one_to_answer_the_world_keeps_the_wall_clocks_pace() -> triq::Result {
    // Told that no one answers, there is nothing to be in step with: half a second of the wall
    // clock is half a second of the world's time, and no more.
    let name = unique("noone");
    let runtime = Runtime::new(&name)?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let other = std::thread::spawn(move || -> triq::Result {
        std::thread::sleep(Duration::from_millis(500));
        triq::Remote::open(&name)?.shutdown()
    });
    let started = Instant::now();
    physics.run_in_step(|_, _| Ok(Answer::NoOne))?;
    let wall = started.elapsed().as_secs_f64();
    other.join().expect("the other program ends")?;
    let world = physics.time();
    assert!(world <= wall + DT && world >= wall / 2.0, "the world is at {world} s after {wall} s");
    Ok(())
}
