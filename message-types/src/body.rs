//! The bodies of a physics world, as a list for whatever draws them.
use crate::Motion;
use triq::prelude::*;

/// What a body is drawn as: the numbers [`Body::shape`] may be.
pub mod shapes {
    pub const BALL: u32 = 0;
    pub const BOX: u32 = 1;
    pub const UNICYCLE: u32 = 2;
    pub const MULTIROTOR: u32 = 3;
    pub const FIXED_WING: u32 = 4;
}

/// One body of a physics world: what it is called, what it looks like and where it is.
///
/// A world sends all of its bodies as one list, `[Body]`, with a [`World`] beside it, each
/// time it steps. Whatever draws them draws those in the newest list: a body that is new to
/// the list has been made, and one that is gone from it has been removed. The axes are those
/// of a [`Motion`], and the place is from the world's origin.
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Body")]
pub struct Body {
    /// The name of the body's node, with zeros after it.
    pub name: [u8; 32],
    /// One of [`shapes`].
    pub shape: u32,
    /// How large it is, in metres: the width of the smallest ball about its centre that holds
    /// all of it. A drawing of it is made to fit that ball, so a cube this large has edges of
    /// `size / √3`.
    pub size: f32,
    pub position: [f64; 3],
    pub attitude: [f64; 4],
}

impl Body {
    /// A node's name is at most 32 characters, each of one byte, so all of it is kept.
    pub fn new(name: &str, shape: u32, size: f32, position: [f64; 3], attitude: [f64; 4]) -> Self {
        let mut kept = [0; 32];
        let length = name.len().min(kept.len());
        kept[..length].copy_from_slice(&name.as_bytes()[..length]);
        Self { name: kept, shape, size, position, attitude }
    }

    pub fn name(&self) -> &str {
        let length = self.name.iter().position(|byte| *byte == 0).unwrap_or(self.name.len());
        std::str::from_utf8(&self.name[..length]).unwrap_or_default()
    }
}

/// What a world's list of bodies is, beside the bodies.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("World")]
pub struct World {
    /// Seconds since the world started: when the bodies were where the list says.
    pub time: f64,
}

impl Default for Body {
    fn default() -> Self {
        Self::new("", shapes::BALL, 0.0, Motion::ORIGIN.position, Motion::ORIGIN.attitude)
    }
}
