//! Depth from two cameras side by side, as a triq node.
//!
//! A program asks this crate for two things, and each is one call:
//!
//! - [`offer`] puts `stereo_depth_cpu` nodes on the program's runtime. Each
//!   takes the pictures of two cameras, `u8[] + Frame`, and the `Mounts` they
//!   ride, and sends metres as `f32[] + Depth`.
//! - [`views`] adds the views of those messages to the program's window of
//!   views: `depth_view`, and `frame_view` for the pictures a depth map came
//!   from. It needs the `views` feature.
//!
//! The two programs that come with the crate do one each.
//!
//! `node.rs` is the node: it takes a picture from each camera, pairs the two
//! by when they were sent (`pairing.rs`), has a [`Matcher`] find every left
//! pixel in the right picture (`matcher.rs` and its folder), cleans up what
//! came of it (`post.rs`), and sends metres (`geometry.rs`) by the baseline
//! that [`baseline_m`], here, takes from the mounts the cameras ride.
//! `synthetic.rs` is a spoofed stereo rig to test all of it against, and
//! `metrics.rs` how good an answer is. The messages and their views are in
//! `triq-message-types`, where whoever hears a depth map finds them.
mod geometry;
pub mod grey;
pub mod matcher;
pub mod metrics;
mod node;
pub mod pairing;
pub mod post;
pub mod synthetic;

pub use geometry::{depth_m, disparity_px, focal_px, metres, nearest_m};
pub use matcher::{CpuMatcher, CpuStereo};
pub use node::{Matched, Matcher, Stage, Stereo, StereoPorts};

use serde::{Deserialize, Serialize};
use triq_message_types::{MOUNTS, Mounts};

/// The kind of node this crate offers.
pub const KIND: &str = "stereo_depth_cpu";

/// Offer depth nodes on `runtime`, as the kind `stereo_depth_cpu`. The
/// runtime runs each on the thread it is placed on, and the matching itself
/// on every core: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<CpuStereo>(KIND)
}

/// Add the views of what this crate sends and hears to a window of views:
/// `depth_view`, which draws a depth map, and `frame_view`, for the two
/// pictures it came from. Both colour or scale large messages, which is
/// work: a window that has them gives its runtime a pool for them. Each is
/// in the window once, whichever crates ask for it.
#[cfg(feature = "views")]
pub fn views(views: &mut triq_views::Views) -> triq::Result {
    triq_message_types::depth_view(views)?;
    triq_message_types::frame_view(views)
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
    /// How far apart the two cameras are while the node has heard no mounts: until it hears the
    /// first, and always when nothing is wired to its `mounts`, as for cameras that ride nothing
    /// that sends them. The default is triq-simulator-bevy's rig's `spacing`.
    pub baseline_m: f32,
    /// Which of the mounts it hears the left camera rides, and which the right one: the cameras'
    /// own `mount` settings, typed here once more. While mounts are heard, the distance between
    /// these two is the baseline.
    pub left_mount: u32,
    pub right_mount: u32,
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
            left_mount: 0,
            right_mount: 1,
            pair_within_ms: 4.0,
            matching: MatchParams::default(),
            median: true,
            drop_open_flats: true,
            speckle_px: 0,
        }
    }
}

impl StereoParams {
    /// Why these settings cannot be used, if they cannot.
    pub fn check(&self) -> Result<(), String> {
        let (left, right) = (self.left_mount, self.right_mount);
        if left == right {
            Err(format!("left_mount and right_mount are both {left}: the two cameras ride two mounts"))
        } else if left.max(right) as usize >= MOUNTS {
            Err(format!("left_mount is {left} and right_mount {right}: mounts are numbered 0 to {}", MOUNTS - 1))
        } else {
            self.matching.check()
        }
    }
}

/// How far two mounts may be from side by side: a thousandth of the distance between them off
/// the row, and a thousandth of a radian turned apart. A rig keeps its mounts in a row to a few
/// millionths. At 320 x 240 and sixty degrees, the first moves a point at most 0.06 pixels off
/// its row (a thousandth of 63, the largest disparity searched), and the second about 0.2 pixels
/// (a thousandth of the focal length, 208 pixels).
const OFF_ROW: f64 = 1e-3;
const TURNED_RAD: f64 = 1e-3;

/// Why the mounts heard give no baseline.
#[derive(Debug, Clone, PartialEq)]
pub enum Unusable {
    /// They do not say how far apart the two cameras are: one of the two mounts is not there, a
    /// number is not finite, or the two are in one place.
    NoDistance(String),
    /// They say the two cameras are not as the matching takes them to be, the right one beside
    /// the left one along the left one's own right, both facing the same way. What two cameras
    /// placed otherwise see cannot be matched.
    NotSideBySide(String),
}

/// How far apart, in metres, two cameras are that ride mounts `left` and `right` of `mounts`: the
/// distance between the two mounts, if the right one is beside the left one along its own right
/// and they face the same way. The world's axes are north, east and down, a mount's own front,
/// right and down.
pub fn baseline_m(mounts: &Mounts, left: u32, right: u32) -> Result<f32, Unusable> {
    let mount = |index: u32| {
        let missing = format!("mount {index} is not there: the mounts heard have a count of {}", mounts.count);
        let mount = mounts.get(index).ok_or(Unusable::NoDistance(missing))?;
        let finite = mount.position.iter().chain(&mount.attitude).all(|number| number.is_finite());
        if !finite || length(&mount.attitude) == 0.0 {
            let (at, facing) = (mount.position, mount.attitude);
            let problem = format!("mount {index} is not a place and a turn: at {at:?}, facing {facing:?}");
            return Err(Unusable::NoDistance(problem));
        }
        Ok(mount)
    };
    let (from, to) = (mount(left)?, mount(right)?);
    let apart: [f64; 3] = std::array::from_fn(|axis| to.position[axis] - from.position[axis]);
    let distance = length(&apart);
    let baseline = distance as f32;
    if baseline == 0.0 {
        return Err(Unusable::NoDistance(format!("mounts {left} and {right} are in one place")));
    }
    if !baseline.is_finite() {
        return Err(Unusable::NoDistance(format!("mounts {left} and {right} are {distance} m apart: not a distance")));
    }
    let [ahead, across, below] = unturned(from.attitude, apart);
    if across <= 0.0 || ahead.hypot(below) > OFF_ROW * distance {
        return Err(Unusable::NotSideBySide(format!(
            "mount {right} is not beside mount {left} along its right: it is {ahead:.3} m ahead of it, \
             {across:.3} m to its right and {below:.3} m below it"
        )));
    }
    // Of two unit quaternions, the cosine of half the turn between them is their dot product. A
    // quaternion and its negative are the same turn.
    let dot: f64 = from.attitude.iter().zip(&to.attitude).map(|(a, b)| a * b).sum();
    let cos_half = (dot / (length(&from.attitude) * length(&to.attitude))).abs().min(1.0);
    let turned = 2.0 * cos_half.acos();
    if turned > TURNED_RAD {
        return Err(Unusable::NotSideBySide(format!("mounts {left} and {right} face {turned:.4} rad apart")));
    }
    Ok(baseline)
}

fn length(parts: &[f64]) -> f64 {
    parts.iter().map(|part| part * part).sum::<f64>().sqrt()
}

/// `vector`, given along the world's axes, along the own axes of something whose attitude is
/// `attitude`: turned by the attitude's conjugate, made unit, as `v + 2w(q × v) + 2q × (q × v)`.
fn unturned(attitude: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let size = length(&attitude);
    let [x, y, z, w] = attitude.map(|part| part / size);
    let q = [-x, -y, -z];
    let cross =
        |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let twice = cross(q, vector).map(|part| 2.0 * part);
    let again = cross(q, twice);
    std::array::from_fn(|axis| vector[axis] + w * twice[axis] + again[axis])
}
