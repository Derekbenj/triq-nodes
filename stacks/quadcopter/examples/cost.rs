//! What quadcopters cost: `cargo run --release -p triq-stack-quadcopter --example cost`.
//!
//! For each kind, for 1, 5 and 20 quadcopters in one world, on a runtime of its own whose pool has
//! four threads, and for 20 on two threads and on one: the threads of the program, how long one
//! step of the world takes, and how long after it every quadcopter's stack has answered it. A
//! stack has answered a step when its manager has sent the trajectory, its follower the command
//! and its cascade the wrench worked out from the body's state of that step, or on its estimate
//! from the estimate of that step: the cascade answers at once with the command it already has,
//! so its wrench alone says nothing of the manager and the follower, whose answers it takes at the
//! next step. On its estimate, its estimator has answered a step when it has sent its status for
//! the IMU's reading of it, as it does from the first. First standing on the ground, and then
//! flying, each to its own waypoint 3 m north and 3 m up, or on its estimate at its least height,
//! 11.82 m, which it climbs to the height it takes off to on the way to. The world is stepped as
//! fast as the stacks answer, not on the wall clock: at 400 Hz every answer must come within the
//! step, 2.5 ms, to be heard at the next.
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{ControlCommand, EstimatorStatus, Trajectory, Wrench};
use triq_physics_rapier::{Physics, WorldSettings};
use triq_stack_quadcopter::{POOL, QUADCOPTER, QUADCOPTER_TRUTH, Quadcopter, offer};

/// What every quadcopter's manager, follower and cascade send, and its estimator's status.
#[derive(Ports)]
struct Bench {
    trajectory: Input<Trajectory>,
    command: Input<ControlCommand>,
    wrench: Input<Wrench>,
    status: Input<EstimatorStatus>,
}

/// How long the steps and the answers took, in microseconds.
#[derive(Default)]
struct Timed {
    step: Vec<f64>,
    answer: Vec<f64>,
}

fn main() -> triq::Result {
    // The least height a quadcopter on its estimate flies at.
    let least = Quadcopter::default().manager_on_estimate().map_err(Error::Mismatch)?.min_height;
    for (kind, up) in [(QUADCOPTER_TRUTH, 3.0), (QUADCOPTER, least)] {
        println!("\n{kind}\n");
        println!(
            "| Quadcopters | Pool | Threads | Standing: a step | Flying: a step | Flying: until every stack has answered | Later than 2.5 ms |"
        );
        println!("| ---: | ---: | ---: | --- | --- | --- | ---: |");
        for (count, pool) in [(1, 4), (5, 4), (20, 4), (20, 2), (20, 1)] {
            cost(kind, up, count, pool)?;
        }
    }
    triq::release();
    Ok(())
}

/// What `count` quadcopters of `kind` cost on a pool of `pool` threads, flying to their waypoints
/// `up` metres up, as a row of the table.
fn cost(kind: &str, up: f64, count: usize, pool: usize) -> triq::Result {
    let name = format!("x{}{kind}{count}on{pool}", std::process::id());
    let runtime = Runtime::builder(&name).pool(POOL, pool).start()?;
    let mut world = offer(&runtime, WorldSettings::default())?;
    let bench: Bench = runtime.attach("bench")?;
    let names: Vec<String> = (0..count).map(|index| format!("q{index}")).collect();
    let estimating = if kind == QUADCOPTER { count } else { 0 };
    for name in &names {
        runtime.spawn_kind(kind, name, Placement::Dedicated, json!(null))?;
        runtime.connect(&format!("{name}.manager/trajectory"), "bench/trajectory")?;
        runtime.connect(&format!("{name}.follower/command"), "bench/command")?;
        runtime.connect(&format!("{name}.cascade/wrench"), "bench/wrench")?;
        if estimating > 0 {
            runtime.connect(&format!("{name}.estimator/status"), "bench/status")?;
        }
    }
    let standing = steps(&mut world, &bench, (0, estimating), 2000)?;
    // They stand in a row east of the origin, each the width of its ball, 1.0655 m, from the last.
    for (index, name) in names.iter().enumerate() {
        let waypoint = json!([{ "position": [3.0, 1.0655 * index as f64, -up] }]);
        runtime.set_params(&format!("{name}.planner"), json!({ "waypoints": waypoint }))?;
    }
    wait_for_missions(&runtime, &names);
    // Each stack answers whole from a step or two after its manager heard its mission.
    steps(&mut world, &bench, (count, estimating), 10)?;
    // Some 12 s of world time: on the truth it takes off and flies there; on its estimate it takes
    // off for some 50 s.
    let flying = steps(&mut world, &bench, (count, estimating), 4800)?;
    let late = flying.answer.iter().filter(|answer| **answer > 2500.0).count();
    println!(
        "| {count} | {pool} | {} | {} | {} | {} | {late} of {} |",
        threads(),
        summary(&standing.step),
        summary(&flying.step),
        summary(&flying.answer),
        flying.answer.len()
    );
    Ok(())
}

/// Step `world` `steps` times, each time waiting until `answering` stacks and estimators have
/// answered it, or two seconds.
fn steps(world: &mut Physics, bench: &Bench, answering: (usize, usize), steps: usize) -> triq::Result<Timed> {
    let (stacks, estimators) = answering;
    let mut timed = Timed::default();
    for _ in 0..steps {
        let started = Instant::now();
        world.step()?;
        let stepped = Instant::now();
        let time = world.time();
        let (mut trajectories, mut commands, mut wrenches, mut statuses) = (0, 0, 0, 0);
        let deadline = stepped + Duration::from_secs(2);
        let answered = |trajectories, commands, wrenches, statuses| {
            [trajectories, commands, wrenches].iter().all(|answers| *answers >= stacks) && statuses >= estimators
        };
        while !answered(trajectories, commands, wrenches, statuses) && Instant::now() < deadline {
            while let Some(trajectory) = bench.trajectory.recv()? {
                trajectories += usize::from(trajectory.time == time);
            }
            while let Some(command) = bench.command.recv()? {
                commands += usize::from(command.time == time);
            }
            while let Some(wrench) = bench.wrench.recv()? {
                wrenches += usize::from(wrench.time == time);
            }
            while let Some(status) = bench.status.recv()? {
                statuses += usize::from(status.time == time);
            }
        }
        timed.step.push((stepped - started).as_secs_f64() * 1e6);
        if stacks + estimators > 0 {
            timed.answer.push(stepped.elapsed().as_secs_f64() * 1e6);
        }
    }
    Ok(timed)
}

/// Wait until each quadcopter's manager has heard its mission: its planner sends once a second.
fn wait_for_missions(runtime: &Runtime, names: &[String]) {
    let deadline = Instant::now() + Duration::from_secs(10);
    let heard = |name: &String| {
        let manager = runtime.inventory().nodes.into_iter().find(|node| node.name == format!("{name}.manager"));
        let inputs = manager.into_iter().flat_map(|node| node.inputs);
        inputs.filter(|input| input.port.name == "mission").flat_map(|input| input.sources).any(|s| s.received > 0)
    };
    while !names.iter().all(heard) && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// The threads of this program, as `ps` counts them.
fn threads() -> usize {
    let pid = std::process::id().to_string();
    let listed = std::process::Command::new("ps").args(["-M", "-p", &pid]).output();
    listed.map_or(0, |listed| String::from_utf8_lossy(&listed.stdout).lines().count().saturating_sub(1))
}

/// The median and the 99th percentile of `times`, in microseconds, and the most.
fn summary(times: &[f64]) -> String {
    let mut sorted = times.to_vec();
    sorted.sort_by(f64::total_cmp);
    let at = |share: f64| sorted[((sorted.len() - 1) as f64 * share).round() as usize];
    format!("{:.0} µs, p99 {:.0}, most {:.0}", at(0.5), at(0.99), at(1.0))
}
