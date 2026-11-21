//! A depth map.
#[cfg(feature = "views")]
mod view;

use triq::prelude::{Fields, ZeroCopySend};
#[cfg(feature = "views")]
pub use view::{DEPTH_VIEW, DepthViewParams, DepthViewPorts, DepthViews, Spacing, depth_view};

/// What a depth map is, beside its numbers. The numbers are metres along the left camera's
/// view axis, one per pixel of the left picture, row after row: NaN where the node could not
/// tell, infinite where the two pictures agree that something is too far to measure.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Depth")]
pub struct Depth {
    pub width: u32,
    pub height: u32,
    /// Counts the depth maps this node has sent.
    pub number: u64,
    /// The `Frame::number` of each picture of the pair.
    pub left: u64,
    pub right: u64,
    /// How far apart the two pictures were sent.
    pub skew_us: u32,
    /// How long it took from taking the pair to sending this map.
    pub compute_us: u32,
    /// Pictures taken in and never used since the last map: two for every pair passed over.
    pub dropped: u32,
    /// How much of the map has an answer, in thousandths.
    pub known_permille: u32,
    pub focal_px: f32,
    pub baseline_m: f32,
}
