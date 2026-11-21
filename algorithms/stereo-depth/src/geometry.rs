//! Lenses, disparities and metres, for two pinhole cameras side by side.
use crate::{INVALID, SUBPIXEL};

/// The focal length in pixels of a camera `height` pixels tall whose vertical field of view is
/// `fov_degrees`, as Bevy's is. Pixels are square, so it is the same across.
pub fn focal_px(height: u32, fov_degrees: f32) -> f32 {
    height as f32 / 2.0 / (fov_degrees.to_radians() / 2.0).tan()
}

/// How far away a point is that the two pictures see `disparity_px` apart. Infinite at none.
pub fn depth_m(disparity_px: f32, focal_px: f32, baseline_m: f32) -> f32 {
    focal_px * baseline_m / disparity_px
}

/// How far apart the two pictures see a point `depth_m` away.
pub fn disparity_px(depth_m: f32, focal_px: f32, baseline_m: f32) -> f32 {
    focal_px * baseline_m / depth_m
}

/// The nearest depth a search of `disparities` can see: the largest disparity is one less.
pub fn nearest_m(disparities: u32, focal_px: f32, baseline_m: f32) -> f32 {
    depth_m(disparities.max(2) as f32 - 1.0, focal_px, baseline_m)
}

/// A matcher's disparities, in sixteenths of a pixel, as metres: NaN where it had no answer.
pub fn metres(disparity: &[u16], focal_px: f32, baseline_m: f32) -> Vec<f32> {
    let scale = focal_px * baseline_m * SUBPIXEL as f32;
    disparity.iter().map(|&d| if d == INVALID { f32::NAN } else { scale / d as f32 }).collect()
}
