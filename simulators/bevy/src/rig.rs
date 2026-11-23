//! How a controller moves the rig. Plain arithmetic; no engine, no transport.
//!
//! The world's axes are north, east and down, and the rig's own are front, right and down.
use crate::RigParams;
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::time::Duration;
use triq_message_types::{MOUNTS, Motion, Mounts, Pose, XboxState};

const MAX_PITCH: f32 = FRAC_PI_2 - 0.01;

/// What an accelerometer on something that is still feels: one g, upward.
const STILL: [f32; 3] = [0.0, 0.0, -9.81];

/// Where the rig is and which way it faces.
#[derive(Debug, Clone)]
pub struct RigState {
    translation: [f32; 3],
    /// Positive is turned to the right, seen from above.
    yaw: f32,
    /// Positive is tilted front up.
    pitch: f32,
}

impl RigState {
    pub fn new(params: &RigParams) -> Self {
        Self { translation: params.translation, yaw: params.yaw, pitch: params.pitch.clamp(-MAX_PITCH, MAX_PITCH) }
    }

    /// Advance by `dt`. Without a connected controller the rig stays put.
    ///
    /// The left stick moves over the ground relative to where the rig faces,
    /// the right stick turns and tilts, and the triggers raise and lower.
    pub fn step(&mut self, controller: Option<&XboxState>, params: &RigParams, dt: Duration) {
        let Some(controller) = controller.filter(|controller| controller.connected) else { return };
        let dt = dt.as_secs_f32();
        let [left_x, left_y] = stick(controller.left_x, controller.left_y, params.deadzone);
        let [right_x, right_y] = stick(controller.right_x, controller.right_y, params.deadzone);
        let lift =
            trigger(controller.right_trigger, params.deadzone) - trigger(controller.left_trigger, params.deadzone);
        let (moved, turned) = (params.move_speed * dt, params.turn_speed * dt);
        // Up on a stick is a negative value, and means forward.
        let (forward, right) = (-left_y, left_x);
        let (sin, cos) = self.yaw.sin_cos();
        self.translation[0] += (cos * forward - sin * right) * moved;
        self.translation[1] += (sin * forward + cos * right) * moved;
        self.translation[2] -= lift * moved;
        self.yaw = (self.yaw + right_x * turned + PI).rem_euclid(TAU) - PI;
        self.pitch = (self.pitch - right_y * turned).clamp(-MAX_PITCH, MAX_PITCH);
    }

    pub fn pose(&self) -> Pose {
        let (sin_yaw, cos_yaw) = (self.yaw * 0.5).sin_cos();
        let (sin_pitch, cos_pitch) = (self.pitch * 0.5).sin_cos();
        Pose {
            translation: self.translation,
            // A turn of yaw about down, and then one of pitch about the rig's own right.
            rotation: [-sin_yaw * sin_pitch, cos_yaw * sin_pitch, sin_yaw * cos_pitch, cos_yaw * cos_pitch],
        }
    }

    /// The rig's mounts at `time`: a row of points across it, evenly spaced along its own
    /// right and centred on it, each facing the way the rig does. Mount 0 is the leftmost.
    ///
    /// A rig is moved by hand, not by forces, and how it speeds up is not known. Its mounts
    /// say where they are and which way they face, and that they are still: no velocity, no
    /// turning, and what an accelerometer feels at rest. They are for cameras to ride.
    pub fn mounts(&self, params: &RigParams, time: f64) -> Mounts {
        let pose = self.pose();
        // The world's up, along the rig's own axes: the rig's turn, undone.
        let [x, y, z, w] = pose.rotation;
        let specific_force = Pose { rotation: [-x, -y, -z, w], ..Pose::IDENTITY }.offset(STILL).translation;
        let count = (params.mounts as usize).min(MOUNTS);
        let mut mounts = Mounts { count: count as u32, ..Default::default() };
        for (index, mount) in mounts.mount[..count].iter_mut().enumerate() {
            let along = (index as f32 - (count as f32 - 1.0) / 2.0) * params.spacing;
            let at = pose.offset([0.0, along, 0.0]);
            *mount = Motion {
                time,
                position: at.translation.map(f64::from),
                attitude: at.rotation.map(f64::from),
                specific_force: specific_force.map(f64::from),
                ..Motion::ORIGIN
            };
        }
        mounts
    }
}

/// A stick as x and y from -1 to 1, with the deadzone removed and the rest rescaled.
fn stick(x: i16, y: i16, deadzone: f32) -> [f32; 2] {
    let unit = |raw: i16| if raw < 0 { f32::from(raw) / 32768.0 } else { f32::from(raw) / 32767.0 };
    let (x, y) = (unit(x), unit(y));
    let length = x.hypot(y);
    if length <= deadzone {
        return [0.0; 2];
    }
    let scale = (length.min(1.0) - deadzone) / (1.0 - deadzone) / length;
    [x * scale, y * scale]
}

fn trigger(raw: i16, deadzone: f32) -> f32 {
    let value = f32::from(raw.max(0)) / 32767.0;
    if value <= deadzone { 0.0 } else { (value - deadzone) / (1.0 - deadzone) }
}
