//! How something moves, as a body to draw: the list a physics world sends of its bodies, with one
//! body in it. A vehicle is drawn from its estimate so, where there is no world, or beside its
//! own body in a world, to see how far its estimate is from it.
mod node;

pub use node::{ShownNode, ShownPorts};

use serde::{Deserialize, Serialize};
use triq_message_types::{Body, Motion, World, shapes};

/// What each shape is called in the settings.
const SHAPES: [(&str, u32); 5] = [
    ("ball", shapes::BALL),
    ("box", shapes::BOX),
    ("unicycle", shapes::UNICYCLE),
    ("multirotor", shapes::MULTIROTOR),
    ("fixed_wing", shapes::FIXED_WING),
];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ShownSettings {
    /// What the body is called in the list: 1 to 32 characters.
    pub name: String,
    /// What it is drawn as: `ball`, `box`, `unicycle`, `multirotor` or `fixed_wing`.
    pub shape: String,
    /// How large it is drawn, in metres: the width of the smallest ball about its centre that
    /// holds it.
    pub size: f64,
}

impl Default for ShownSettings {
    fn default() -> Self {
        // As large as the reference multirotor is drawn: the ball about its box of 0.74 by 0.74
        // by 0.2 m.
        Self { name: "shown".into(), shape: "multirotor".into(), size: 1.0655 }
    }
}

/// A motion as a body to draw.
#[derive(Debug, Clone, PartialEq)]
pub struct Shown {
    name: String,
    shape: u32,
    size: f32,
}

impl Shown {
    pub fn new(settings: ShownSettings) -> Result<Self, String> {
        let ShownSettings { name, shape, size } = settings;
        if name.is_empty() || name.len() > 32 {
            return Err(format!("name is {name:?}: it must be 1 to 32 characters"));
        }
        let Some((_, shape)) = SHAPES.iter().find(|(called, _)| *called == shape) else {
            let known: Vec<&str> = SHAPES.iter().map(|(called, _)| *called).collect();
            return Err(format!("shape is {shape:?}: it must be one of {}", known.join(", ")));
        };
        if !(size.is_finite() && size > 0.0) {
            return Err(format!("size is {size} m: it must be more than 0"));
        }
        Ok(Self { name, shape: *shape, size: size as f32 })
    }

    /// The body to draw for `motion`, and the time it is of; or why `motion` is no place to
    /// draw one.
    pub fn body(&self, motion: &Motion) -> Result<(Body, World), String> {
        let numbers = [motion.time].into_iter().chain(motion.position).chain(motion.attitude);
        if !numbers.clone().all(f64::is_finite) {
            return Err(format!("the motion is {motion:?}: its time, place and attitude must be numbers"));
        }
        let body = Body::new(&self.name, self.shape, self.size, motion.position, motion.attitude);
        Ok((body, World { time: motion.time }))
    }
}
