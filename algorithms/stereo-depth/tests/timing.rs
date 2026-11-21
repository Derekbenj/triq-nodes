//! How long the CPU takes for a depth map. Run in release: `cargo test --release -p triq-algorithm-stereo-depth --test timing -- --ignored --nocapture`.
use std::time::{Duration, Instant};
use triq_algorithm_stereo_depth::CpuMatcher;
use triq_algorithm_stereo_depth::grey::Grey;
use triq_algorithm_stereo_depth::synthetic::{Rig, Scene};
use triq_algorithm_stereo_depth::{MatchParams, Matcher};

fn median(mut times: Vec<Duration>) -> Duration {
    times.sort();
    times[times.len() / 2]
}

#[test]
#[ignore = "a measurement: run in release"]
fn a_depth_map_fits_its_budget() {
    for (width, height, disparities, budget_ms) in [(320, 240, 64, 20), (640, 480, 128, 150)] {
        let seen = Scene::bevy().textured().render(&Rig::bevy(width, height));
        let left = Grey::from_rgba(&seen.left, seen.width, seen.height).unwrap();
        let right = Grey::from_rgba(&seen.right, seen.width, seen.height).unwrap();
        let params = MatchParams { disparities, ..Default::default() };
        let mut matcher = CpuMatcher::default();
        let mut times = Vec::new();
        for _ in 0..12 {
            let start = Instant::now();
            matcher.disparities(&left, &right, &params).unwrap();
            times.push(start.elapsed());
        }
        let took = median(times);
        let stages: Vec<String> =
            matcher.stages().iter().map(|s| format!("{} {:.2} ms", s.name, s.took.as_secs_f64() * 1e3)).collect();
        println!(
            "{width} x {height}, {disparities} disparities: {:.2} ms ({})",
            took.as_secs_f64() * 1e3,
            stages.join(", ")
        );
        assert!(took < Duration::from_millis(budget_ms), "{took:?} is over {budget_ms} ms");
    }
}
