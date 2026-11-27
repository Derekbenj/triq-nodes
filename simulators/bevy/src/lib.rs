//! A Bevy scene whose rig and cameras are triq nodes, and that draws the bodies of physics worlds.
//!
//! A program asks this crate for two things, and each is one call:
//!
//! - [`app`] builds the scene, with `rig` and `camera` nodes offered on the
//!   program's runtime, and a node of its own, `bodies`, that draws the
//!   bodies of every physics world wired to it. It needs the `engine`
//!   feature, which is Bevy. [`runtime`] hands back the runtime it keeps, for
//!   a group of its kinds.
//! - [`views`] adds the views of the messages the scene sends to the
//!   program's window of views: `frame_view` and `pose_view`. It needs the
//!   `views` feature.
//!
//! The two programs that come with the crate do one each.
//!
//! This file holds the settings of the nodes, when a camera sends, and which
//! of the mounts it has heard a camera is placed by. `rig.rs` is how a
//! controller moves the rig, `bodies.rs` what a body is drawn as and which
//! bodies are drawn, `frames.rs` is where north, east and down become Bevy's
//! axes, and `scene.rs` is the Bevy program. The messages and their views are
//! in `triq-message-types`, where whoever hears a camera or a rig finds them.
pub mod bodies;
pub mod frames;
mod rig;
#[cfg(feature = "engine")]
mod scene;

pub use rig::RigState;
#[cfg(feature = "engine")]
pub use scene::{BODIES, CAMERA, Drawn, NameOf, Overview, RIG, app, overview, runtime};

use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{Body, Frame, Mounts, Pose, World, XboxState};

/// Add the views of what this crate sends to a window of views:
/// `frame_view`, which draws a camera's pictures, and `pose_view`, which says
/// where a rig is. A frame view scales pictures down, which is work: a
/// window that has them gives its runtime a pool for them. Each is in the
/// window once, whichever crates ask for it.
#[cfg(feature = "views")]
pub fn views(views: &mut triq_views::Views) -> triq::Result {
    triq_message_types::frame_view(views)?;
    triq_message_types::pose_view(views)
}

/// What a rig sends has the world's axes north, east and down, and the rig's own front,
/// right and down, as everything that moves here has.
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
    /// The mounts of whatever the camera rides on: a rig, or a body of a physics world.
    pub mounts: Input<Mounts>,
    /// Frames are large: each listener keeps only the newest two.
    #[port(queue = 2)]
    pub image: Output<[u8], Frame>,
}

/// The program's own node, which is always there: it draws the bodies of every physics world
/// wired to it.
#[derive(Ports)]
pub struct BodiesPorts {
    /// Each world's list of all its bodies, one list each time it steps.
    pub bodies: Input<[Body], World>,
}

/// A rig's settings. All of them can be changed while it runs; a new starting
/// pose puts the rig there.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RigParams {
    /// Where it starts: metres north, east and down. Up is a negative down.
    pub translation: [f32; 3],
    /// Which way it starts facing, in radians from north. Positive is to the right, seen from above.
    pub yaw: f32,
    /// How far its front starts tilted up, in radians.
    pub pitch: f32,
    /// Metres per second with a stick or trigger fully pressed.
    pub move_speed: f32,
    /// Radians per second with the right stick fully pressed.
    pub turn_speed: f32,
    /// How far a stick or trigger must move before it counts, from 0 to 1.
    pub deadzone: f32,
    /// The rig stops if it has heard nothing from its controller for this long.
    pub timeout_ms: u64,
    /// How many mounts the rig has for cameras, in a row across it, and how far apart they
    /// are. A rig has room for eight.
    pub mounts: u32,
    pub spacing: f32,
}

impl Default for RigParams {
    fn default() -> Self {
        Self {
            translation: [-6.0, 0.0, -1.5],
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
    /// Which mount the camera rides, of those it hears.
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

/// What the cameras heard of what they ride on in one frame, and which of it each is placed by.
///
/// Each camera hears what it rides on for itself. Two cameras on one body are asked one after
/// the other, and the body may send in between: placed each by its own newest, they would be
/// a step apart, which for a pair of cameras is a wrong distance between them. So every camera
/// first puts what it heard here, and each is then placed by the newest any of them heard from
/// the same output.
///
/// A camera is only placed by what another heard while it hears that output itself. An output
/// numbers what it sends, so a camera that was unwired falls behind the others' numbers, and
/// is left where it is: nothing here follows an output by its name.
#[derive(Default)]
pub struct Heard {
    /// By the output they came from: the number they were sent with, and the mounts.
    newest: HashMap<String, (u64, Mounts)>,
}

impl Heard {
    /// How far past a camera's own newest the newest from the same output may be. Two cameras
    /// that both hear an output are never further apart than what it sent between asking one
    /// and asking the other.
    const AHEAD: u64 = 2;

    /// Forget what was heard. It is asked afresh at every frame.
    pub fn clear(&mut self) {
        self.newest.clear();
    }

    /// A camera heard `mounts` from `source`, which numbered them `number`.
    pub fn hear(&mut self, source: &str, number: u64, mounts: Mounts) {
        if self.newest.get(source).is_none_or(|newest| newest.0 < number) {
            self.newest.insert(source.to_owned(), (number, mounts));
        }
    }

    /// The mounts to place a camera by, whose own newest from `source` was numbered `own`:
    /// the newest heard from it this frame, unless the camera is not keeping up with them.
    pub fn newest(&self, source: &str, own: u64) -> Option<&Mounts> {
        let (number, mounts) = self.newest.get(source)?;
        (own..=own + Self::AHEAD).contains(number).then_some(mounts)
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
