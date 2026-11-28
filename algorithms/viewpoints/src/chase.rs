//! A camera that follows a body: where it is, and which way it looks.
//!
//! The camera is `distance` from the body, `elevation` above it, and at `bearing` round it: from
//! the way the body faces, so that it turns with the body and stays behind it, or from north, so
//! that it stays on one side and the body is seen to turn. It looks at the body, and it is level:
//! its right is along the ground, whatever the body's tilt, so the horizon is level in its
//! picture and the body's tilt is seen. It comes to where it should be with a lag, so that a
//! body that jumps, or an estimate that is noisy, does not shake the picture.
//!
//! Places are north, east and down from the world's origin, in metres, and angles in radians.
mod node;

pub use node::{ChaseNode, ChasePorts};

use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use triq_message_types::{Motion, XboxState};

/// The highest and the lowest it goes round the body: 85° above it and below it. Straight above,
/// no way of holding the camera is level.
const HIGHEST: f64 = 85.0 * PI / 180.0;

/// The nearest a controller brings it, in metres.
const NEAREST: f64 = 0.5;

/// The longest a controller moves it for between two motions, in seconds: motions further apart
/// than this, as after a pause, do not swing it round.
const LONGEST_STEP: f64 = 0.1;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ChaseSettings {
    /// Metres from the body to the camera: more than 0.
    pub distance: f64,
    /// Where the camera is round the body, to the right of the way the body faces, or of north if
    /// it does not follow the heading: 0 is in front of it, π behind it, π/2 to its right.
    pub bearing: f64,
    /// How far above the body it is, as an angle seen from the body: 0 is level with it, and less
    /// than 0 below it. No more than 85° either way.
    pub elevation: f64,
    /// Whether its bearing is from the way the body faces, so that it turns with the body.
    pub follows_heading: bool,
    /// Seconds: how long it takes to close all but e⁻¹ of the way to where it should be. 0 puts
    /// it there at once.
    pub lag: f64,
    /// Radians a second: how fast a controller's right stick, held over, takes it round the body
    /// and above it.
    pub orbit_speed: f64,
    /// Metres a second: how fast a controller's triggers, pulled home, bring it nearer and take
    /// it further.
    pub zoom_speed: f64,
    /// How far a stick or a trigger may be from rest and count as at rest: 0 or more, less than 1.
    pub deadzone: f64,
    /// Whether the stick takes it round the body the other way. As it is, the stick held right
    /// takes it clockwise seen from above: from behind the body toward the body's left, so that
    /// the picture turns to the right. Reversed, the camera goes the way the stick does.
    pub reverse_round: bool,
    /// Whether the stick takes it up the other way. As it is, the stick held up takes it higher.
    pub reverse_up: bool,
}

impl Default for ChaseSettings {
    fn default() -> Self {
        Self {
            distance: 4.0,
            bearing: PI,
            elevation: 20.0 * PI / 180.0,
            follows_heading: true,
            lag: 0.3,
            orbit_speed: 1.5,
            zoom_speed: 3.0,
            deadzone: 0.1,
            reverse_round: false,
            reverse_up: false,
        }
    }
}

impl ChaseSettings {
    /// Why these settings put a camera nowhere, if they do.
    pub fn check(&self) -> Result<(), String> {
        if !(self.distance.is_finite() && self.distance > 0.0) {
            return Err(format!("distance is {} m: it must be more than 0", self.distance));
        }
        if !self.bearing.is_finite() {
            return Err(format!("bearing is {} rad: it must be a number", self.bearing));
        }
        if self.elevation.is_nan() || self.elevation.abs() > HIGHEST {
            return Err(format!(
                "elevation is {} rad: it must be within 85°, {HIGHEST:.4} rad, of level",
                self.elevation
            ));
        }
        for (name, value) in [("lag", self.lag), ("orbit_speed", self.orbit_speed), ("zoom_speed", self.zoom_speed)] {
            if !(value.is_finite() && value >= 0.0) {
                return Err(format!("{name} is {value}: it must be 0 or more"));
            }
        }
        if !(0.0..1.0).contains(&self.deadzone) {
            return Err(format!("deadzone is {}: it must be 0 or more, and less than 1", self.deadzone));
        }
        Ok(())
    }
}

/// A camera that follows one body, and what it remembers from one motion to the next.
#[derive(Debug, Clone, PartialEq)]
pub struct Chase {
    settings: ChaseSettings,
    /// Where it is round the body now: its settings', as a controller has moved them since.
    distance: f64,
    bearing: f64,
    elevation: f64,
    /// The way the body last faced over the ground, to the right of north.
    heading: f64,
    /// Where the camera was at the last motion, and that motion's time.
    place: Option<DVec3>,
    last: Option<f64>,
}

impl Chase {
    pub fn new(settings: ChaseSettings) -> Result<Self, String> {
        settings.check()?;
        let ChaseSettings { distance, bearing, elevation, .. } = settings;
        Ok(Self { settings, distance, bearing, elevation, heading: 0.0, place: None, last: None })
    }

    /// New settings: it is round the body where they say, whatever a controller did before, and
    /// comes there from where it is with their lag. Refused, nothing changes.
    pub fn set(&mut self, settings: ChaseSettings) -> Result<(), String> {
        settings.check()?;
        (self.distance, self.bearing, self.elevation) = (settings.distance, settings.bearing, settings.elevation);
        self.settings = settings;
        Ok(())
    }

    /// Where the camera is for a body that moves as `motion` says, told what `controller` says:
    /// its place, and its attitude, front toward the body and right along the ground, with the
    /// motion's time. Nothing else of it is a number that means anything.
    ///
    /// A motion that is not all numbers is refused, and changes nothing. One older than the last
    /// is of a world that started again, and the camera is where it should be at once.
    pub fn step(&mut self, motion: &Motion, controller: Option<&XboxState>) -> Result<Motion, String> {
        let numbers = [motion.time].into_iter().chain(motion.position).chain(motion.attitude);
        let turn = DQuat::from_array(motion.attitude);
        if !numbers.clone().all(f64::is_finite) || turn.length_squared() == 0.0 {
            return Err(format!("the motion is {motion:?}: its time, place and attitude must be numbers"));
        }
        let body = DVec3::from_array(motion.position);
        let started_again = self.last.is_some_and(|last| motion.time < last);
        let dt = self.last.filter(|_| !started_again).map(|last| motion.time - last);
        if let (Some(dt), Some(controller)) = (dt, controller.filter(|controller| controller.connected)) {
            self.steer(controller, dt.min(LONGEST_STEP));
        }
        // The way it faces over the ground: none, pitched straight up or down, and then the last.
        let front = turn.normalize() * DVec3::X;
        if front.x.hypot(front.y) > 1e-6 {
            self.heading = front.y.atan2(front.x);
        }
        let around = self.bearing + if self.settings.follows_heading { self.heading } else { 0.0 };
        let (rise, along) = self.elevation.sin_cos();
        let wanted = body + self.distance * DVec3::new(along * around.cos(), along * around.sin(), -rise);
        let place = match (self.place.filter(|_| !started_again), dt) {
            (Some(place), Some(dt)) if self.settings.lag > 0.0 => {
                place + (wanted - place) * (1.0 - (-dt / self.settings.lag).exp())
            }
            _ => wanted,
        };
        (self.place, self.last) = (Some(place), Some(motion.time));
        Ok(Motion {
            time: motion.time,
            position: place.to_array(),
            attitude: looking(place, body, around),
            ..Motion::ORIGIN
        })
    }

    /// Move it round the body as `controller` says, for `dt` seconds: the right stick round and
    /// up, each the other way if its settings say so, the right trigger nearer, the left further.
    fn steer(&mut self, controller: &XboxState, dt: f64) {
        let ChaseSettings { orbit_speed, zoom_speed, deadzone, reverse_round, reverse_up, .. } = self.settings;
        let [right, down] = stick(controller.right_x, controller.right_y, deadzone);
        let nearer = trigger(controller.right_trigger, deadzone) - trigger(controller.left_trigger, deadzone);
        let way = |reversed: bool| if reversed { -1.0 } else { 1.0 };
        self.bearing += way(reverse_round) * right * orbit_speed * dt;
        // Up on a stick is a negative value.
        self.elevation = (self.elevation - way(reverse_up) * down * orbit_speed * dt).clamp(-HIGHEST, HIGHEST);
        self.distance = (self.distance - nearer * zoom_speed * dt).max(NEAREST.min(self.distance));
    }
}

/// The attitude of a camera at `place` that looks at `body`, level: its front toward the body,
/// its right along the ground, and its down what is left. Where it is at the body, or straight
/// above or below it, it looks the way it would from `around` the body.
fn looking(place: DVec3, body: DVec3, around: f64) -> [f64; 4] {
    let inward = DVec3::new(-around.cos(), -around.sin(), 0.0);
    let front = (body - place).try_normalize().unwrap_or(inward);
    let right = DVec3::Z.cross(front).try_normalize().unwrap_or(DVec3::Z.cross(inward));
    let down = front.cross(right);
    DQuat::from_mat3(&DMat3::from_cols(front, right, down)).to_array()
}

/// A stick's two numbers as parts of its travel, -1 to 1, with nothing inside the dead zone and
/// all of it at the edge.
fn stick(x: i16, y: i16, deadzone: f64) -> [f64; 2] {
    let part = |raw: i16| if raw < 0 { f64::from(raw) / 32768.0 } else { f64::from(raw) / 32767.0 };
    let (x, y) = (part(x), part(y));
    let length = x.hypot(y);
    if length <= deadzone {
        return [0.0; 2];
    }
    let scale = (length.min(1.0) - deadzone) / (1.0 - deadzone) / length;
    [x * scale, y * scale]
}

/// A trigger's number as a part of its travel, 0 to 1, with nothing inside the dead zone.
fn trigger(raw: i16, deadzone: f64) -> f64 {
    let part = f64::from(raw.max(0)) / 32767.0;
    if part <= deadzone { 0.0 } else { (part - deadzone) / (1.0 - deadzone) }
}
