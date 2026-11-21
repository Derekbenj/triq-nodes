//! The CPU matcher on the spoofed rig's pictures, followed by the node's clean-ups, scored against the truth.
use triq_algorithm_stereo_depth::CpuMatcher;
use triq_algorithm_stereo_depth::grey::Grey;
use triq_algorithm_stereo_depth::metrics::{Score, score};
use triq_algorithm_stereo_depth::post::clean;
use triq_algorithm_stereo_depth::synthetic::{Rig, Scene, Seen};
use triq_algorithm_stereo_depth::{MatchParams, Matcher, StereoParams, focal_px};

/// The sky that stays invented is the sky seen through triq-simulator-bevy's gate: framed on every side by the
/// posts, the crossbar and the far edge of the floor. To two cameras, flat sky seen through a frame
/// looks exactly like a flat panel filling it, so it is filled like one. Everything else of the sky
/// is unknown.
const GATE: f32 = 0.15;

/// What the matcher alone gives, and what the node sends once its clean-ups are done.
fn both(seen: &Seen, params: MatchParams) -> (Score, Score) {
    let left = Grey::from_rgba(&seen.left, seen.width, seen.height).unwrap();
    let right = Grey::from_rgba(&seen.right, seen.width, seen.height).unwrap();
    let raw = CpuMatcher::default().disparities(&left, &right, &params).expect("matched");
    let cleaned = clean(raw.clone(), &left, &StereoParams { matching: params, ..Default::default() });
    let (raw, cleaned) = (score(&raw, seen, params.disparities), score(&cleaned, seen, params.disparities));
    println!("{params:?}\n  matcher alone: {raw:?}\n  as sent:       {cleaned:?}");
    (raw, cleaned)
}

fn matched(seen: &Seen, params: MatchParams) -> Score {
    both(seen, params).1
}

#[test]
fn a_textured_wall_is_matched_to_a_fraction_of_a_pixel() {
    // A distance whose disparity is not a whole number of pixels.
    let distance = focal_px(240, 60.0) * 0.24 / 13.3;
    let seen = Scene::wall(distance).textured().render(&Rig::at_origin(320, 240));
    let score = matched(&seen, MatchParams::default());
    assert!(score.known > 0.95 && score.bad1 < 0.01 && score.mean_error < 0.25, "{score:?}");
}

#[test]
fn the_textured_bevy_scene_is_mostly_right() {
    let seen = Scene::bevy().textured().render(&Rig::bevy(320, 240));
    let score = matched(&seen, MatchParams::default());
    assert!(score.known > 0.85 && score.bad1 < 0.05 && score.invented < GATE, "{score:?}");
}

#[test]
fn in_the_simulators_flat_colours_it_answers_less_and_seldom_invents_the_sky() {
    let seen = Scene::bevy().render(&Rig::bevy(320, 240));
    let score = matched(&seen, MatchParams::default());
    assert!(score.known > 0.3 && score.bad1 < 0.2 && score.invented < GATE, "{score:?}");
}

#[test]
fn eight_paths_do_at_least_as_well_as_four() {
    let seen = Scene::bevy().textured().render(&Rig::bevy(320, 240));
    let four = matched(&seen, MatchParams { paths: 4, ..Default::default() });
    let eight = matched(&seen, MatchParams { paths: 8, ..Default::default() });
    assert!(eight.bad1 <= four.bad1 * 1.05 && eight.known >= four.known * 0.98, "4: {four:?}\n8: {eight:?}");
}

#[test]
fn brightness_keeps_flat_faces_from_matching_the_flat_sky() {
    let seen = Scene::bevy().render(&Rig::bevy(320, 240));
    let census_alone = matched(&seen, MatchParams { ad_cap: 0, ..Default::default() });
    let with_brightness = matched(&seen, MatchParams { ad_cap: 16, ..Default::default() });
    assert!(
        with_brightness.bad1 <= census_alone.bad1,
        "census alone: {census_alone:?}\nwith brightness: {with_brightness:?}"
    );
}

#[test]
fn semi_global_matching_alone_fills_the_sky_and_the_clean_ups_take_it_back_out() {
    let seen = Scene::bevy().textured().render(&Rig::bevy(320, 240));
    let (raw, cleaned) = both(&seen, MatchParams::default());
    assert!(raw.invented > 0.3, "what leaks in from the floor and the blocks: {raw:?}");
    assert!(cleaned.invented < GATE, "{cleaned:?}");
    assert!(cleaned.known > raw.known - 0.02, "the textured scene loses almost nothing else: {cleaned:?}");
}
