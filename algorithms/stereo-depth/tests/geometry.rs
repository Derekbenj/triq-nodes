//! Lenses, disparities and metres. Plain arithmetic.
use triq_algorithm_stereo_depth::{INVALID, depth_m, disparity_px, focal_px, metres, nearest_m};

#[test]
fn the_focal_length_follows_bevys_vertical_field_of_view() {
    assert!((focal_px(240, 60.0) - 207.846).abs() < 1e-3);
    assert!((focal_px(480, 60.0) - 415.692).abs() < 1e-3);
    // Ninety degrees: half the height is exactly the focal length.
    assert!((focal_px(240, 90.0) - 120.0).abs() < 1e-3);
}

#[test]
fn depth_and_disparity_undo_each_other() {
    let (f, b) = (focal_px(240, 60.0), 0.24);
    assert!((disparity_px(5.0, f, b) - 9.977).abs() < 1e-3, "{}", disparity_px(5.0, f, b));
    assert!((depth_m(disparity_px(3.7, f, b), f, b) - 3.7).abs() < 1e-5);
    // Nothing between the two pictures: as far as can be.
    assert_eq!(depth_m(0.0, f, b), f32::INFINITY);
}

#[test]
fn a_range_of_disparities_sees_no_nearer_than_its_largest() {
    let (f, b) = (focal_px(240, 60.0), 0.24);
    assert!((nearest_m(64, f, b) - f * b / 63.0).abs() < 1e-5);
    assert!(nearest_m(128, f, b) < nearest_m(64, f, b));
}

#[test]
fn sixteenths_of_a_pixel_become_metres_and_unknown_becomes_nan() {
    let (f, b) = (focal_px(240, 60.0), 0.24);
    let depth = metres(&[160, INVALID, 0, 8], f, b);
    assert!((depth[0] - f * b / 10.0).abs() < 1e-5);
    assert!(depth[1].is_nan());
    assert_eq!(depth[2], f32::INFINITY);
    assert!((depth[3] - f * b * 2.0).abs() < 1e-3, "half a pixel");
}
