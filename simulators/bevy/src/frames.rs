//! North, east and down, as Bevy has them.
//!
//! Everything this crate hears and sends has the world's axes north, east and down, and a
//! body's own axes front, right and down. Bevy's world has x to the east, y up and z to the
//! south, and a Bevy camera looks along its own -z, with x to its right and y up. So one
//! change of axes takes the world's to Bevy's world, and a body's own to those of a Bevy
//! camera that looks where the body faces. This file is the one place it is made.

/// A place, or any direction, in Bevy's axes.
pub fn position(north_east_down: [f64; 3]) -> [f32; 3] {
    let [north, east, down] = north_east_down;
    [east as f32, -down as f32, -north as f32]
}

/// An attitude, as the rotation of the Bevy thing that has it. The x, y and z of a quaternion
/// are a direction, the axis it turns about, and change as any direction does. Its w stays.
pub fn rotation(attitude: [f64; 4]) -> [f32; 4] {
    let [x, y, z, w] = attitude;
    let [x, y, z] = position([x, y, z]);
    [x, y, z, w as f32]
}
