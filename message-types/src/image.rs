//! A camera's picture.
#[cfg(feature = "views")]
mod view;

#[cfg(feature = "views")]
pub use view::{FRAME_VIEW, FrameViewPorts, FrameViews, frame_view, scaled};

use triq::prelude::*;

/// What a camera frame is, beside its pixels. The pixels are RGBA, 4 bytes
/// each, row after row; this travels with them as the message's header.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Frame")]
pub struct Frame {
    pub width: u32,
    pub height: u32,
    /// Counts the frames this camera has sent.
    pub number: u64,
}
