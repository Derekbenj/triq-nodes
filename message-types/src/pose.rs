//! Where something is.
#[cfg(feature = "views")]
mod view;

use triq::prelude::*;
#[cfg(feature = "views")]
pub use view::{POSE_VIEW, PoseViews, pose_view};

/// Where something is: a position, and a rotation as an x, y, z, w quaternion.
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Pose")]
pub struct Pose {
    pub translation: [f32; 3],
    pub rotation: [f32; 4],
}

impl Pose {
    pub const IDENTITY: Self = Self { translation: [0.0; 3], rotation: [0.0, 0.0, 0.0, 1.0] };

    /// This pose moved by `offset`, where `offset` is measured in this pose's own axes.
    pub fn offset(&self, offset: [f32; 3]) -> Self {
        let [x, y, z, w] = self.rotation;
        // Rotate the offset by the quaternion.
        let t = [
            2.0 * (y * offset[2] - z * offset[1]),
            2.0 * (z * offset[0] - x * offset[2]),
            2.0 * (x * offset[1] - y * offset[0]),
        ];
        let turned = [
            offset[0] + w * t[0] + y * t[2] - z * t[1],
            offset[1] + w * t[1] + z * t[0] - x * t[2],
            offset[2] + w * t[2] + x * t[1] - y * t[0],
        ];
        Self { translation: std::array::from_fn(|axis| self.translation[axis] + turned[axis]), rotation: self.rotation }
    }
}

impl Default for Pose {
    fn default() -> Self {
        Self::IDENTITY
    }
}
