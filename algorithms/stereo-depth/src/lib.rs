//! Depth from two cameras side by side, as a triq node.
//!
//! A program asks this crate for two things, and each is one call:
//!
//! - [`offer`] puts `stereo_depth_cpu` nodes on the program's runtime. Each
//!   takes the pictures of two cameras, `u8[] + Frame`, and sends metres as
//!   `f32[] + Depth`.
//! - [`views`] adds the views of that to the program's window of views:
//!   `depth_view`, and `frame_view` for the pictures a depth map came from.
//!   It needs the `views` feature.
//!
//! The two programs that come with the crate do one each.
//!
//! `node.rs` is the node: it takes a picture from each camera, pairs the two
//! by when they were sent (`pairing.rs`), has a [`Matcher`] find every left
//! pixel in the right picture (`matcher.rs` and its folder), cleans up what
//! came of it (`post.rs`), and sends metres (`geometry.rs`). `synthetic.rs`
//! is a spoofed stereo rig to test all of it against, and `metrics.rs` how
//! good an answer is. The messages are in `triq-message-types`.
mod geometry;
pub mod grey;
pub mod matcher;
pub mod metrics;
mod node;
pub mod pairing;
pub mod post;
pub mod synthetic;
#[cfg(feature = "views")]
mod view;

pub use geometry::{depth_m, disparity_px, focal_px, metres, nearest_m};
pub use matcher::{CpuMatcher, CpuStereo};
pub use node::{Matched, Matcher, Stage, Stereo, StereoPorts};
#[cfg(feature = "views")]
pub use view::{DEPTH_VIEW, DepthViewParams, DepthViewPorts, DepthViews, Spacing};

use serde::{Deserialize, Serialize};

/// The kind of node this crate offers.
pub const KIND: &str = "stereo_depth_cpu";

/// Offer depth nodes on `runtime`, as the kind `stereo_depth_cpu`. The
/// runtime runs each on the thread it is placed on, and the matching itself
/// on every core: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<CpuStereo>(KIND)
}

/// Add this crate's kinds of view to a window of views: `depth_view`, which
/// draws a depth map, and `frame_view`, for the two pictures it came from.
/// Both colour or scale large messages, which is work: a window that has
/// them gives its runtime a pool for them. The view of a picture comes with
/// its message, and is in the window once, whichever crates ask for it.
#[cfg(feature = "views")]
pub fn views(views: &mut triq_views::Views) -> triq::Result {
    views.add(DepthViews::new(views.runtime(), views.window())?);
    triq_message_types::views(views)
}

/// A matcher's disparities are in sixteenths of a pixel.
pub const SUBPIXEL: u16 = 16;
/// A pixel the matcher would not answer for.
pub const INVALID: u16 = u16::MAX;

/// How pictures are matched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct MatchParams {
    /// Disparities searched, from 0 to one less than this, in whole pixels: a multiple of 4, up to 256.
    pub disparities: u32,
    /// The penalty for a step of one pixel in disparity between neighbours, and for any bigger jump.
    pub p1: u32,
    pub p2: u32,
    /// From how many directions costs are gathered: 4, or 8 with the diagonals.
    pub paths: u32,
    /// By how much, in percent, the best match must beat every other that is not its neighbour.
    pub uniqueness: u32,
    /// Keep a match only if the right picture's own best match points back to it.
    pub lr_check: bool,
    /// The most a difference in brightness adds to a match's cost: a quarter of the difference in
    /// grey, up to this. 0 matches on census alone.
    pub ad_cap: u32,
}

impl Default for MatchParams {
    fn default() -> Self {
        // A little brightness beside census: on triq-simulator-bevy's own renders it was better on every count.
        Self { disparities: 64, p1: 10, p2: 120, paths: 8, uniqueness: 10, lr_check: true, ad_cap: 16 }
    }
}

impl MatchParams {
    /// Why these settings cannot be used, if they cannot.
    pub fn check(&self) -> Result<(), String> {
        let problem = if self.disparities == 0 || self.disparities > 256 || !self.disparities.is_multiple_of(4) {
            format!("disparities is {}: it must be a multiple of 4, from 4 to 256", self.disparities)
        } else if self.paths != 4 && self.paths != 8 {
            format!("paths is {}: it must be 4 or 8", self.paths)
        } else if self.p1 == 0 || self.p1 > self.p2 {
            format!("p1 is {} and p2 {}: p1 must be at least 1 and no more than p2", self.p1, self.p2)
        } else if self.p2 > 4000 {
            // Eight paths of costs up to 127 + p2 each must still add up inside 16 bits.
            format!("p2 is {}: it must be no more than 4000", self.p2)
        } else if self.uniqueness >= 100 {
            format!("uniqueness is {}%: it must be less than 100", self.uniqueness)
        } else if self.ad_cap > 64 {
            format!("ad_cap is {}: it must be no more than 64", self.ad_cap)
        } else {
            return Ok(());
        };
        Err(problem)
    }
}

/// A depth node's settings. All of them can be changed while it runs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StereoParams {
    /// The cameras' vertical field of view. The default is that of triq-simulator-bevy's cameras.
    pub fov_degrees: f32,
    /// How far apart the two cameras are: the rig's `spacing` times the mounts between them.
    pub baseline_m: f32,
    /// Two pictures pair when they were sent at most this far apart: under half a frame at
    /// 120 frames a second, so that pictures of neighbouring frames never pair.
    pub pair_within_ms: f32,
    #[serde(flatten)]
    pub matching: MatchParams,
    /// A 3 x 3 median over the disparities once they are matched.
    pub median: bool,
    /// Flat regions that run off the picture, such as the sky, are unknown rather than filled in.
    pub drop_open_flats: bool,
    /// Islands of disparity smaller than this many pixels are dropped. 0 keeps them.
    pub speckle_px: u32,
}

impl Default for StereoParams {
    fn default() -> Self {
        Self {
            fov_degrees: 60.0,
            baseline_m: 0.24,
            pair_within_ms: 4.0,
            matching: MatchParams::default(),
            median: true,
            drop_open_flats: true,
            speckle_px: 0,
        }
    }
}
