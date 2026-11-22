//! How right a disparity map is, against the spoofed rig's truth.
use triq_algorithm_stereo_depth::metrics::score;
use triq_algorithm_stereo_depth::synthetic::{Rig, Scene};
use triq_algorithm_stereo_depth::{INVALID, SUBPIXEL};

fn exact(truth: &[f32]) -> Vec<u16> {
    truth.iter().map(|d| (d * SUBPIXEL as f32).round() as u16).collect()
}

#[test]
fn the_truth_scores_perfectly() {
    let seen = Scene::bevy().textured().render(&Rig::bevy(160, 120));
    let score = score(&exact(&seen.disparity), &seen, 64);
    assert!(score.pixels > 5000);
    assert_eq!((score.known, score.bad1, score.bad2), (1.0, 0.0, 0.0));
    assert!(score.mean_error < 0.04);
    assert_eq!(score.invented, 0.0);
}

#[test]
fn errors_of_more_than_a_pixel_count_as_bad_and_unknown_pixels_count_as_unknown() {
    let seen = Scene::wall(2.0).textured().render(&Rig::at_origin(160, 120));
    let mut answer = exact(&seen.disparity);
    let n = answer.len();
    for (i, d) in answer.iter_mut().enumerate() {
        match i % 4 {
            0 => *d += 24,     // 1.5 px off: bad-1 but not bad-2
            1 => *d = INVALID, // no answer
            _ => {}
        }
    }
    let score = score(&answer, &seen, 64);
    assert!((score.known - 0.75).abs() < 0.02, "{}", score.known);
    assert!((score.bad1 - 1.0 / 3.0).abs() < 0.02, "{}", score.bad1);
    assert_eq!(score.bad2, 0.0);
    assert!(n > 0);
}

#[test]
fn an_answer_for_the_sky_is_invented() {
    let seen = Scene::bevy().render(&Rig::bevy(160, 120));
    let mut answer = exact(&seen.disparity);
    for d in &mut answer {
        if *d == 0 {
            *d = 5 * SUBPIXEL;
        }
    }
    assert!(score(&answer, &seen, 64).invented > 0.99);
}
