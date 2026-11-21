//! The messages that triq peripherals, simulators and algorithms send each other.
//!
//! A message is kept here, and not with the crate that sends it, so that the
//! crate that hears it needs nothing of the sender's: a depth node takes a
//! camera's pictures whether the camera is a simulator's or a real one. A
//! message is plain data and depends on nothing but triq.
//!
//! | File | The messages |
//! | --- | --- |
//! | `gamepad.rs` | [`XboxState`]: what a game controller is doing |
//! | `pose.rs` | [`Pose`], and [`Mounts`]: where a rig is, and where cameras sit on it |
//! | `image.rs` | [`Frame`]: what a camera's picture is, beside its pixels |
//! | `depth.rs` | [`Depth`]: what a depth map is, beside its metres |
//!
//! With the `views` feature, `image/view.rs` is the view of a camera's
//! picture, [`FrameViews`]: every project with a camera wants it, whatever the
//! camera is. The view of any other message is with the crate that sends it.
mod depth;
mod gamepad;
mod image;
mod pose;

pub use depth::Depth;
pub use gamepad::{XboxState, buttons};
pub use image::Frame;
#[cfg(feature = "views")]
pub use image::{FRAME_VIEW, FrameViewPorts, FrameViews, scaled};
pub use pose::{Mounts, Pose};
