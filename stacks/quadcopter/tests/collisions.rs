//! Two quadcopters made to collide in the air, in rapier's world over triq, and what becomes of
//! each: whether it flies on to where it was going, or ends on the ground, and how it lies there.
//!
//! Each flies on its body's own state (`quadcopter_truth`), on a straight leg through a place
//! in the air, timed so that both are there together, at the leg's fastest. They come at
//! different speeds, their ways at different angles to each other, and with one of them a little
//! to one side of the other, or above it; or one of them stays at the place and the other flies
//! into it. They meet 10 m up, and lower. Last, several are sent to hold at one and the same
//! place. A quadcopter collides as its box, 0.74 by 0.74 by 0.2 m.
//!
//! `cargo test --release -p triq-stack-quadcopter --test collisions -- --ignored --nocapture`
//! prints what becomes of every one of them.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::json;
use triq_message_types::Motion;
use triq_message_types::phases::HOLDING;
use triq_stack_quadcopter::runtime;

/// How long they are watched after they meet, in seconds of the world's time: one that flies on
/// has held at the end of its leg by then, and one that fell has come to rest.
const AFTER: f64 = 25.0;

/// One collision: how fast each flies as they meet, the angle between their ways, and how far
/// the second passes to the side of the first's way and above it.
#[derive(Debug, Clone, Copy)]
struct Case {
    /// Metres a second, each.
    speed: f64,
    /// Degrees between the ways they fly: 180 is head on, 90 across, 30 nearly alongside. None
    /// for a first that stays where they meet, which the second flies into from behind.
    angle: Option<f64>,
    /// Metres the second's way is to the right of the place, and above it.
    aside: f64,
    above: f64,
    /// Metres above the ground that they meet.
    height: f64,
}

/// What became of one quadcopter.
#[derive(Debug, Clone, PartialEq)]
enum End {
    /// It holds at the end of its leg, level.
    FliesOn,
    /// It is in the air, and not where it was going.
    Adrift,
    /// It lies on the ground, tilted this many degrees from upright.
    Down(f64),
}

#[derive(Debug, Clone)]
struct Fate {
    end: End,
    /// The most it was tilted from upright after they met, in degrees.
    tilted: f64,
    /// The lowest it came after they met, in metres above the ground.
    lowest: f64,
    /// What any node of its stack said was wrong.
    said: Option<String>,
}

#[derive(Debug, Clone)]
struct Met {
    /// Whether their boxes came to overlap, taken as level.
    touched: bool,
    /// How near their centres came, in metres, and how fast one was moving past the other as
    /// they first touched, in metres a second: or, if they did not, as they were nearest.
    nearest: f64,
    closing: f64,
    fates: [Fate; 2],
}

/// Degrees a body is tilted from upright: between its own down and the world's.
fn tilt(motion: &Motion) -> f64 {
    let [x, y, ..] = motion.attitude;
    (1.0 - 2.0 * (x * x + y * y)).clamp(-1.0, 1.0).acos().to_degrees()
}

fn speed(motion: &Motion) -> f64 {
    motion.velocity.iter().map(|part| part * part).sum::<f64>().sqrt()
}

/// Fly the two of `case` at each other, and say what became of them. `tag` names its runtime.
fn collide(case: Case, tag: &str) -> triq::Result<Met> {
    let runtime = runtime(&unique(tag))?;
    let mut test = Test::new(&runtime)?;
    let names = ["a", "b"];
    for name in names {
        test.spawn(name)?;
    }
    assert!(test.until(1.0, |heard| heard.state.len() == 2)?, "{:?}", test.heard.state);

    // A leg long enough to be flown at its speed half way within what a leg may accelerate: a
    // quintic leg of length l flown in 1.875 l / v is at v half way, and asks 5.77 l / t² at most.
    let half = (0.5 * case.speed * case.speed).max(5.0);
    let place = [0.0, 0.0, -case.height];
    // The first flies north, or stays; the second's way is turned from it, to the east.
    let turned = case.angle.unwrap_or(0.0).to_radians();
    let ways = [[1.0, 0.0], [turned.cos(), turned.sin()]];
    let stays = [case.angle.is_none(), false];
    let mut ends = [[0.0; 3]; 2];
    for (index, name) in names.iter().enumerate() {
        let [north, east] = ways[index];
        // To the right of its way, and above.
        let (aside, above) = if index == 1 { (case.aside, case.above) } else { (0.0, 0.0) };
        let through = [place[0] - east * aside, place[1] + north * aside, place[2] - above];
        let reach = if stays[index] { 0.0 } else { half };
        let start = [through[0] - north * reach, through[1] - east * reach, through[2]];
        ends[index] = [through[0] + north * reach, through[1] + east * reach, through[2]];
        runtime.change_params(&format!("{name}.body"), json!({ "position": start }))?;
        runtime.change_params(&format!("{name}.manager"), json!({ "limits": { "max_speed": case.speed.max(3.0) } }))?;
    }
    // Each hangs where it was put until its stack first drives it. Both are given their missions
    // before the world is stepped again, so that both set off at the same step.
    test.until(0.2, |_| false)?;
    for (index, name) in names.iter().enumerate() {
        test.mission(name, json!([{ "position": ends[index], "speed": case.speed }]))?;
    }

    // They meet half way through their legs.
    let meet = test.world.time() + 1.875 * half / case.speed;
    let (mut touched, mut nearest, mut closing) = (false, f64::INFINITY, 0.0);
    let (mut tilted, mut lowest) = ([0.0f64; 2], [f64::INFINITY; 2]);
    test.until(1.875 * half / case.speed + AFTER, |heard| {
        let (a, b) = (&heard.state["a"], &heard.state["b"]);
        let apart: Vec<f64> = (0..3).map(|axis| a.position[axis] - b.position[axis]).collect();
        let distance = apart.iter().map(|part| part * part).sum::<f64>().sqrt();
        let passing = (0..3).map(|axis| (a.velocity[axis] - b.velocity[axis]).powi(2)).sum::<f64>().sqrt();
        if !touched && distance < nearest {
            closing = passing;
        }
        nearest = nearest.min(distance);
        touched |= apart[0].abs() < 0.74 && apart[1].abs() < 0.74 && apart[2].abs() < 0.2;
        if a.time >= meet - 0.5 {
            for (index, motion) in [a, b].into_iter().enumerate() {
                tilted[index] = tilted[index].max(tilt(motion));
                lowest[index] = lowest[index].min(-motion.position[2]);
            }
        }
        false
    })?;

    let fates = [0, 1].map(|index| fate(&test, names[index], ends[index], tilted[index], lowest[index]));
    Ok(Met { touched, nearest, closing, fates })
}

/// What became of the quadcopter `name`, which was to hold at `end`: as the bench last heard it.
fn fate(test: &Test<'_>, name: &str, end: [f64; 3], tilted: f64, lowest: f64) -> Fate {
    let motion = &test.heard.state[name];
    let holds = test.heard.in_phase(name, HOLDING, 0) && test.heard.off(name, end) < 0.5;
    let end = if holds && tilt(motion) < 15.0 && speed(motion) < 0.5 {
        End::FliesOn
    } else if -motion.position[2] < 0.8 && speed(motion) < 0.2 {
        End::Down(tilt(motion))
    } else {
        End::Adrift
    };
    let stack = ["body", "planner", "manager", "follower", "cascade"];
    let said = stack.iter().find_map(|part| node(test.runtime, &format!("{name}.{part}"))?.last_error);
    Fate { end, tilted, lowest, said }
}

/// `count` quadcopters in a ring 6 m about a place `height` metres up, all sent to hold at that
/// one place, and what became of each a minute after they came together there.
fn gather(count: usize, height: f64, tag: &str) -> triq::Result<Vec<Fate>> {
    let runtime = runtime(&unique(tag))?;
    let mut test = Test::new(&runtime)?;
    let names: Vec<String> = (0..count).map(|index| format!("q{index}")).collect();
    for name in &names {
        test.spawn(name)?;
    }
    assert!(test.until(1.0, |heard| heard.state.len() == count)?, "{:?}", test.heard.state);
    let place = [0.0, 0.0, -height];
    for (index, name) in names.iter().enumerate() {
        let round = std::f64::consts::TAU * index as f64 / count as f64;
        let start = [6.0 * round.cos(), 6.0 * round.sin(), -height];
        runtime.change_params(&format!("{name}.body"), json!({ "position": start }))?;
    }
    test.until(0.2, |_| false)?;
    for name in &names {
        test.mission(name, json!([{ "position": place }]))?;
    }
    // A leg of 6 m at 3 m/s takes 3.75 s: they are together half way through it.
    let together = test.world.time() + 1.875;
    let (mut tilted, mut lowest) = (vec![0.0f64; count], vec![f64::INFINITY; count]);
    test.until(3.75 + 60.0, |heard| {
        for (index, name) in names.iter().enumerate() {
            let motion = &heard.state[name];
            if motion.time >= together {
                tilted[index] = tilted[index].max(tilt(motion));
                lowest[index] = lowest[index].min(-motion.position[2]);
            }
        }
        false
    })?;
    Ok(names.iter().enumerate().map(|(index, name)| fate(&test, name, place, tilted[index], lowest[index])).collect())
}

fn written(fate: &Fate) -> String {
    let end = match fate.end {
        End::FliesOn => "flies on".to_owned(),
        End::Adrift => "adrift".to_owned(),
        End::Down(tilt) if tilt < 30.0 => format!("down, upright ({tilt:.0}°)"),
        End::Down(tilt) if tilt > 150.0 => format!("down, on its back ({tilt:.0}°)"),
        End::Down(tilt) => format!("down, tipped {tilt:.0}°"),
    };
    let said = fate.said.as_ref().map_or(String::new(), |said| format!("; says: {said}"));
    format!("{end}; tilted {:.0}° at most, {:.1} m at its lowest{said}", fate.tilted, fate.lowest)
}

/// One row of the report: what became of the two of `case`.
fn row(case: Case, number: &mut usize) -> triq::Result {
    *number += 1;
    let met = collide(case, &format!("c{number}"))?;
    let ways = match case.angle {
        Some(180.0) => "head on".to_owned(),
        Some(angle) => format!("{angle:.0}° apart"),
        None => "the first stays".to_owned(),
    };
    let passes = match (case.aside, case.above) {
        (0.0, 0.0) => "through its middle".to_owned(),
        (aside, 0.0) => format!("{aside} m to its side"),
        (_, above) => format!("{above} m above it"),
    };
    let touched = if met.touched { "" } else { " (they did not touch)" };
    println!(
        "| {} m | {} m/s | {ways} | {passes} | {:.2} m{touched} | {:.1} m/s | {} | {} |",
        case.height,
        case.speed,
        met.nearest,
        met.closing,
        written(&met.fates[0]),
        written(&met.fates[1])
    );
    Ok(())
}

#[test]
#[ignore = "a report, which takes minutes: run it with --ignored --nocapture"]
fn what_becomes_of_two_quadcopters_that_collide_in_the_air() -> triq::Result {
    let head =
        "| They meet | Each at | Their ways | The second passes | Nearest | Passing at | The first | The second |";
    let mut number = 0;
    println!("\nTen metres up.\n\n{head}\n| --- | --- | --- | --- | --- | --- | --- | --- |");
    for angle in [Some(180.0), Some(90.0), Some(30.0), None] {
        for speed in [1.0, 2.0, 3.0, 5.0] {
            for (aside, above) in [(0.0, 0.0), (0.5, 0.0), (0.0, 0.15)] {
                row(Case { speed, angle, aside, above, height: 10.0 }, &mut number)?;
            }
        }
    }
    println!("\nLower, head on.\n\n{head}\n| --- | --- | --- | --- | --- | --- | --- | --- |");
    for height in [5.0, 3.0, 1.5] {
        for speed in [2.0, 3.0, 5.0] {
            for (aside, above) in [(0.0, 0.0), (0.0, 0.15)] {
                row(Case { speed, angle: Some(180.0), aside, above, height }, &mut number)?;
            }
        }
    }
    println!("\nSeveral sent to hold at one place, a minute on.\n");
    println!("| How many | How high | Each of them |\n| --- | --- | --- |");
    for (count, height) in [(2, 10.0), (2, 3.0), (4, 10.0), (4, 3.0)] {
        number += 1;
        let fates = gather(count, height, &format!("g{number}"))?;
        let each: Vec<String> = fates.iter().map(written).collect();
        println!("| {count} | {height} m | {} |", each.join("<br>"));
    }
    Ok(())
}

#[test]
fn two_quadcopters_that_meet_head_on_at_the_speed_of_a_mission_both_fly_on() -> triq::Result {
    // Each at 3 m/s, the fastest a mission flies unless told otherwise, 10 m up: they close at
    // 6 m/s, strike, are thrown over by more than half a right angle, and each rights itself and
    // flies on to the end of its leg.
    let met = collide(Case { speed: 3.0, angle: Some(180.0), aside: 0.0, above: 0.0, height: 10.0 }, "on")?;
    assert!(met.touched && met.nearest < 0.74, "{met:?}");
    for fate in &met.fates {
        assert_eq!(fate.end, End::FliesOn, "{met:?}");
        assert!(fate.tilted > 30.0 && fate.lowest > 5.0, "{met:?}");
        assert_eq!(fate.said, None, "{met:?}");
    }
    Ok(())
}
