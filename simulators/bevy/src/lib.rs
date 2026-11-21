//! A Bevy scene whose rig and cameras are triq nodes.
//!
//! A program asks this crate for two things, and each is one call:
//!
//! - [`app`] builds the scene, with `rig` and `camera` nodes offered on the
//!   program's runtime. It needs the `engine` feature, which is Bevy.
//! - [`views`] adds the views of what the scene sends to the program's
//!   window of views: `frame_view` and `pose_view`. It needs the `views` feature.
//!
//! The two programs that come with the crate do one each.
//!
//! This file holds the settings of the nodes and when a camera sends.
//! `rig.rs` is how a controller moves the rig, `scene.rs` the Bevy program,
//! and `view.rs` the view that is written here. The messages are in
//! `triq-message-types`.
mod rig;
#[cfg(feature = "engine")]
mod scene;
#[cfg(feature = "views")]
mod view;

pub use rig::RigState;
#[cfg(feature = "engine")]
pub use scene::{CAMERA, RIG, app, overview};
#[cfg(feature = "views")]
pub use view::POSE_VIEW;

use serde::{Deserialize, Serialize};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{Frame, Mounts, Pose, XboxState};

/// Add this crate's kinds of view to a window of views: `frame_view`, which
/// draws a camera's pictures, and `pose_view`, which says where a rig is.
/// A frame view scales pictures down, which is work: a window that has them
/// gives its runtime a pool for them. It comes with its message, and is in
/// the window once, whichever crates ask for it.
#[cfg(feature = "views")]
pub fn views(views: &mut triq_views::Views) -> triq::Result {
    triq_message_types::views(views)?;
    views.add(triq_views::Latest::new(views.runtime(), POSE_VIEW, view::pose)?);
    Ok(())
}

#[derive(Ports)]
pub struct RigPorts {
    pub controller: Input<XboxState>,
    pub pose: Output<Pose>,
    /// Many cameras and viewers may listen to one rig.
    #[port(subscribers = 32)]
    pub mounts: Output<Mounts>,
}

#[derive(Ports)]
pub struct CameraPorts {
    pub mounts: Input<Mounts>,
    /// Frames are large: each listener keeps only the newest two.
    #[port(queue = 2)]
    pub image: Output<[u8], Frame>,
}

/// A rig's settings. All of them can be changed while it runs; a new starting
/// pose puts the rig there.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RigParams {
    pub translation: [f32; 3],
    pub yaw: f32,
    pub pitch: f32,
    /// Metres per second with a stick or trigger fully pressed.
    pub move_speed: f32,
    /// Radians per second with the right stick fully pressed.
    pub turn_speed: f32,
    /// How far a stick or trigger must move before it counts, from 0 to 1.
    pub deadzone: f32,
    /// The rig stops if it has heard nothing from its controller for this long.
    pub timeout_ms: u64,
    /// How many camera mount points the rig has, and how far apart they are.
    pub mounts: u32,
    pub spacing: f32,
}

impl Default for RigParams {
    fn default() -> Self {
        Self {
            translation: [0.0, 1.5, 6.0],
            yaw: 0.0,
            pitch: 0.0,
            move_speed: 4.0,
            turn_speed: 1.5,
            deadzone: 0.12,
            timeout_ms: 250,
            mounts: 2,
            spacing: 0.24,
        }
    }
}

/// A camera's settings. All of them can be changed while it runs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CameraParams {
    pub width: u32,
    pub height: u32,
    /// Which of the rig's mount points the camera sits on.
    pub mount: u32,
    pub fov_degrees: f32,
    /// Frames sent per second, at most.
    pub hz: f32,
}

impl Default for CameraParams {
    fn default() -> Self {
        Self { width: 320, height: 240, mount: 0, fov_degrees: 60.0, hz: 30.0 }
    }
}

/// Which of the frames a renderer hands it a camera sends: as many a second
/// as it was asked for, and no more.
pub struct Pacing {
    /// When the next picture is due.
    next: Instant,
}

impl Pacing {
    pub fn new(now: Instant) -> Self {
        Self { next: now }
    }

    /// Whether to send the frame that is ready at `now`. `hz` is how many
    /// pictures a second the camera was asked for, and `frame` how far apart
    /// frames come.
    pub fn take(&mut self, now: Instant, hz: f32, frame: Duration) -> bool {
        let period = Duration::from_secs_f32(1.0 / hz.clamp(0.001, 1000.0));
        // Asked for as many pictures as there are frames, or more, a camera
        // sends every frame: there is nothing to choose between. The GPU may
        // hand back two or three together, and all of them go.
        if period < frame + frame / 10 {
            self.next = now;
            return true;
        }
        // Frames are never ready exactly on time. One that is early by less
        // than half a frame is the one that was due, not one to pass over.
        if now + frame / 2 < self.next {
            return false;
        }
        // The next is due a period after this one was due, so that the rate is
        // the one asked for. After a late one, or a long quiet, it is due no
        // sooner than a frame short of a period from now: nothing is made up for.
        self.next = (self.next + period).max(now + period - frame);
        true
    }
}

/// When the next frame of a program that keeps its own time is due: `frame`
/// after this one was due, not after it was done at `now`, so that the rate
/// is the one asked for however long a frame takes. A frame that overran is
/// not made up for: the count starts again from `now`.
pub fn next_frame(due: Instant, frame: Duration, now: Instant) -> Instant {
    (due + frame).max(now)
}

/// Take the padding out of a frame as the GPU returns it, where every row is
/// padded to a fixed stride. Many widths, 1920 among them, have rows that
/// fill their stride, and the frame is left as it is. False, with nothing
/// changed, when `frame` is not a frame of this size.
pub fn unpad(frame: &mut Vec<u8>, width: u32, height: u32) -> bool {
    let (row, rows) = (width as usize * 4, height as usize);
    if row == 0 || rows == 0 || !frame.len().is_multiple_of(rows) || frame.len() / rows < row {
        return false;
    }
    let stride = frame.len() / rows;
    if stride > row {
        // Each row moves up to where the one before it now ends.
        for index in 1..rows {
            frame.copy_within(index * stride..index * stride + row, index * row);
        }
        frame.truncate(row * rows);
    }
    true
}
