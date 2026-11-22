//! The spoofed stereo rig: pictures from two pinhole cameras laid out as triq-simulator-bevy lays them out,
//! with the true answer beside them. Everything else is tested against it, so it is tested first.
use triq_algorithm_stereo_depth::focal_px;
use triq_algorithm_stereo_depth::synthetic::{Block, Rig, Scene};

#[test]
fn a_wall_facing_the_rig_is_seen_shifted_by_f_b_over_z() {
    let rig = Rig::at_origin(320, 240);
    // A distance whose disparity is a whole number of pixels: 20.
    let distance = focal_px(240, 60.0) * 0.24 / 20.0;
    let seen = Scene::wall(distance).textured().render(&rig);
    assert!(seen.disparity.iter().all(|d| (d - 20.0).abs() < 1e-3), "every pixel is 20 px apart");
    // The right camera sees at x - 20 what the left one sees at x.
    let (w, h) = (320, 240);
    let (mut same, mut all) = (0, 0);
    for y in 0..h {
        for x in 20..w {
            all += 1;
            same += (seen.left[(y * w + x) * 4..][..4] == seen.right[(y * w + x - 20) * 4..][..4]) as usize;
        }
    }
    assert!(same as f64 / all as f64 > 0.99, "{same} of {all} pixels match");
    // And it is textured: plenty of different greys.
    let mut greys: Vec<u8> = seen.left.chunks(4).map(|pixel| pixel[1]).collect();
    greys.sort();
    greys.dedup();
    assert!(greys.len() > 50, "{} greys", greys.len());
}

#[test]
fn mount_zero_is_the_left_camera() {
    let rig = Rig::at_origin(320, 240);
    let near = Block { centre: [0.0, 0.0, -2.0], size: [0.4, 0.4, 0.4], colour: [240, 40, 30] };
    let seen = Scene::empty().with(near).render(&rig);
    // Where the red box is in each picture, across.
    let across = |pixels: &[u8]| {
        let red: Vec<usize> = (0..320 * 240).filter(|i| pixels[i * 4] > 120 && pixels[i * 4 + 1] < 80).collect();
        red.iter().map(|i| i % 320).sum::<usize>() as f64 / red.len() as f64
    };
    assert!(across(&seen.left) > across(&seen.right) + 10.0, "the left camera sees it further right");
}

#[test]
fn pixels_only_the_left_camera_sees_are_marked() {
    let rig = Rig::at_origin(320, 240);
    let (f, b) = (focal_px(240, 60.0), 0.24);
    // A box 2 m away in front of a wall 4 m away: a strip of wall just left of the box is hidden from the right camera.
    let near = Block { centre: [0.0, 0.0, -2.2], size: [0.4, 0.4, 0.4], colour: [240, 40, 30] };
    let seen = Scene::wall(4.0).textured().with(near).render(&rig);
    let row = 120;
    let at = |x: usize| row * 320 + x;
    let box_starts = (0..320).find(|x| seen.disparity[at(*x)] > 20.0).expect("the box is on this row");
    let strip = (f * b / 2.0 - f * b / 4.0).round() as usize;
    assert!(!seen.visible[at(box_starts - 2)], "just left of the box");
    assert!(!seen.visible[at(box_starts - strip + 2)], "still in the strip");
    assert!(seen.visible[at(box_starts - strip - 3)], "past the strip");
    assert!(seen.visible[at(box_starts + 5)], "on the box");
    // The left edge: a match there would lie outside the right picture.
    assert!(!seen.visible[at(3)]);
}

#[test]
fn the_bevy_scene_from_where_the_rig_starts_looks_like_the_simulators() {
    let rig = Rig::bevy(320, 240);
    let seen = Scene::bevy().render(&rig);
    let (f, b) = (focal_px(240, 60.0), 0.24);
    // The bottom edge of the picture is floor, about 2.6 m away.
    let bottom = f * b / seen.disparity[239 * 320 + 160];
    assert!((2.4..2.9).contains(&bottom), "{bottom} m");
    // The top row is sky: no disparity, and nothing to match.
    assert_eq!(seen.disparity[160], 0.0);
    assert!(!seen.visible[160]);
    assert_eq!(&seen.left[160 * 4..160 * 4 + 4], &[31, 41, 59, 255], "triq-simulator-bevy's clear colour");
    // Everything in view is between the sky and 20 px.
    assert!(seen.disparity.iter().all(|d| (0.0..20.0).contains(d)));
    // Flat colours: a cube's face is one colour, so few greys in all.
    let mut colours: Vec<&[u8]> = seen.left.chunks(4).collect();
    colours.sort();
    colours.dedup();
    assert!(colours.len() < 40, "{} colours", colours.len());
}

#[test]
fn the_rig_can_turn() {
    let rig = Rig::bevy(160, 120);
    let turned = Rig { yaw: std::f32::consts::FRAC_PI_2, ..rig.clone() };
    // A quarter turn to the left looks along -x, out over the floor's edge: different pictures.
    assert_ne!(Scene::bevy().render(&rig).left, Scene::bevy().render(&turned).left);
}
