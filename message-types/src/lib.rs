//! The messages that triq peripherals, simulators and algorithms send each
//! other, and how each is looked at.
//!
//! A message is kept here, and not with the crate that sends it, so that the
//! crate that hears it needs nothing of the sender's: a depth node takes a
//! camera's pictures whether the camera is a simulator's or a real one. A
//! message is plain data and depends on nothing but triq.
//!
//! | File | The messages |
//! | --- | --- |
//! | `gamepad.rs` | [`XboxState`]: what a game controller is doing |
//! | `pose.rs` | [`Pose`]: where something is |
//! | `image.rs` | [`Frame`]: what a camera's picture is, beside its pixels |
//! | `depth.rs` | [`Depth`]: what a depth map is, beside its metres |
//! | `motion.rs` | [`Motion`], and [`Mounts`]: how a body moves, and how each place on it where sensors and cameras sit moves with it |
//! | `body.rs` | [`Body`], and [`World`]: one of the bodies a physics world lists, and what the list is beside them |
//! | `command.rs` | [`Velocity`], [`Acceleration`], [`Drive`], [`Surfaces`], [`Wrench`], [`Rotors`]: what a body is driven by. [`ControlCommand`], [`AttitudeCommand`]: what a controller is to hold |
//! | `sensor.rs` | [`Imu`], [`Gnss`], [`Barometer`], [`Magnetometer`]: what a vehicle's sensors read |
//! | `estimate.rs` | [`EstimatorStatus`]: how an estimator is doing |
//! | `path.rs` | [`Waypoint`], [`Mission`], [`Trajectory`], [`Navigation`]: where a vehicle is to fly |
//!
//! A view is not a message. It is a way to look at one: it needs the
//! message it draws and nothing of whoever sends it, which is what the
//! message's own file is the place for. With the `views` feature, the folder
//! beside each file holds the view of its message, `view.rs`, and whoever has
//! the message can look at it. Without the feature there is no drawing here.
mod body;
mod command;
mod depth;
mod estimate;
mod gamepad;
mod image;
mod motion;
mod path;
mod pose;
mod sensor;

pub use body::{Body, World, shapes};
pub use command::{
    Acceleration, AttitudeCommand, AttitudeReference, ControlCommand, Drive, ROTORS, Rotors, Surfaces, Velocity,
    Wrench, modes,
};
pub use depth::Depth;
#[cfg(feature = "views")]
pub use depth::{DEPTH_VIEW, DepthViewParams, DepthViewPorts, DepthViews, Spacing, depth_view};
pub use estimate::EstimatorStatus;
#[cfg(feature = "views")]
pub use gamepad::{CONTROLLER_VIEW, ControllerViews, controller_view};
pub use gamepad::{XboxState, buttons};
pub use image::Frame;
#[cfg(feature = "views")]
pub use image::{FRAME_VIEW, FrameViewPorts, FrameViews, frame_view, scaled};
pub use motion::{MOUNTS, Motion, Mounts};
pub use path::{Mission, Navigation, Trajectory, Waypoint, phases};
pub use pose::Pose;
#[cfg(feature = "views")]
pub use pose::{POSE_VIEW, PoseViews, pose_view};
pub use sensor::{Barometer, Gnss, Imu, Magnetometer, fixes};

/// Add every view there is here to a window of views. A crate adds the views
/// of the messages it sends and hears, each by its own call; this is for a
/// program that wants to look at whatever comes.
#[cfg(feature = "views")]
pub fn views(views: &mut triq_views::Views) -> triq::Result {
    controller_view(views)?;
    depth_view(views)?;
    frame_view(views)?;
    pose_view(views)
}

/// Whether a window of views has a kind of view already. Several crates want
/// the same view beside their own, and each asks for it: the first adds it,
/// and the others find it there.
#[cfg(feature = "views")]
fn has(views: &triq_views::Views, kind: &str) -> bool {
    views.runtime().inventory().factories.iter().any(|factory| factory.kind == kind)
}
