//! A quadcopter flown by hand: a game controller, turned into what the cascade flies.
//!
//! The sticks are the Bevy rig's (`triq-simulator-bevy`'s `rig.rs`), read the same way with the
//! same dead zone, so that someone who has flown the rig flies this alike: the left stick moves
//! it forward and to the right of where it faces, the right stick's left and right turn it to
//! the left and the right, and the right trigger raises it and the left lowers it. The right
//! stick's up and down, which tilt the rig, do nothing here: a quadcopter flies level.
//!
//! It sends the cascade the mode `VELOCITY_ALTITUDE_YAW_RATE`: a velocity north and east, a
//! height to hold, and a yaw rate. A velocity alone, `VELOCITY_YAW_RATE`, would hold no height:
//! let go, what pushed the vehicle up or down would leave it there. So the triggers move the
//! height held at the rate they ask, and let go of, the height held is where the vehicle is then,
//! so that it stops there rather than going on to where the height held had got to.
//!
//! A controller that says it is not connected, one never heard, and one not heard for `timeout`
//! seconds of the estimates' time, is no pilot, and is taken as one whose sticks are let go: the
//! vehicle is held where it is. It is not left to fall: a vehicle in the air that heard nothing
//! would stop its rotors.
mod node;

pub use node::{PilotNode, PilotPorts};

use crate::following::LONGEST_STEP;
use crate::position::Body;
use glam::{DMat3, DQuat};
use serde::{Deserialize, Serialize};
use triq_message_types::{ControlCommand, Motion, XboxState, modes};

/// A velocity commander's settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PilotSettings {
    /// How far a stick or trigger must move before it counts, from 0 to less than 1, as the rig's
    /// `deadzone`.
    pub deadzone: f64,
    /// Metres per second over the ground, with the left stick all the way.
    pub max_speed: f64,
    /// Metres per second up, with the right trigger all the way.
    pub max_climb: f64,
    /// Metres per second down, with the left trigger all the way.
    pub max_descent: f64,
    /// Radians per second about the body's own down, with the right stick all the way across.
    pub max_yaw_rate: f64,
    /// Seconds of the estimates' time a controller is believed for after it was last heard: more
    /// than 0, so that one that has gone quiet is never believed for ever.
    pub timeout: f64,
}

impl Default for PilotSettings {
    /// The rig's dead zone and timeout; flightstack's `VelocityLimits` for the speed over the
    /// ground and the yaw rate. It has no rate of climb or descent: these are chosen here.
    fn default() -> Self {
        Self { deadzone: 0.12, max_speed: 3.0, max_climb: 2.0, max_descent: 1.0, max_yaw_rate: 1.0, timeout: 0.25 }
    }
}

impl PilotSettings {
    /// Why these settings make no commander, if they do not.
    pub fn check(&self) -> Result<(), String> {
        if !(self.deadzone >= 0.0 && self.deadzone < 1.0) {
            return Err(format!("deadzone is {}: it must be 0 or more and less than 1", self.deadzone));
        }
        for (name, limit, unit) in [
            ("max_speed", self.max_speed, "m/s"),
            ("max_climb", self.max_climb, "m/s"),
            ("max_descent", self.max_descent, "m/s"),
            ("max_yaw_rate", self.max_yaw_rate, "rad/s"),
        ] {
            if !(limit.is_finite() && limit >= 0.0) {
                return Err(format!("{name} is {limit} {unit}: it must be 0 or more"));
            }
        }
        if !(self.timeout.is_finite() && self.timeout > 0.0) {
            return Err(format!("timeout is {} s: it must be more than 0", self.timeout));
        }
        Ok(())
    }
}

/// A controller as a velocity commander hears it, and what it holds.
#[derive(Debug, Clone, PartialEq)]
pub struct Pilot {
    settings: PilotSettings,
    /// The newest state of the controller, and the time of the first estimate after it came.
    heard: Option<(XboxState, Option<f64>)>,
    /// The time of the last estimate answered.
    last: Option<f64>,
    /// The height it holds, as a down in metres, and whether the triggers moved it at the last
    /// estimate.
    height: Option<Height>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Height {
    down: f64,
    moving: bool,
}

/// What a pilot asks for, each from −1 to 1 with the dead zone taken out.
#[derive(Debug, Clone, Copy, Default)]
struct Sticks {
    forward: f64,
    right: f64,
    up: f64,
    /// To the right, seen from above.
    turn: f64,
}

impl Pilot {
    pub fn new(settings: PilotSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self { settings, heard: None, last: None, height: None })
    }

    /// Take `state` as the controller's from the next estimate on, in place of anything older.
    pub fn hear(&mut self, state: XboxState) {
        self.heard = Some((state, None));
    }

    /// What the cascade is to fly, for a vehicle that moves as `motion` does: it has the motion's
    /// time. An estimate of the same moment as the last is passed over, with none.
    ///
    /// The first estimate, time that goes back (the world started again) and a gap of more than
    /// [`LONGEST_STEP`] start the height held again, where the vehicle is. An estimate with a
    /// number that is not one, or an attitude that is no rotation, is refused with the reason,
    /// and changes nothing.
    pub fn answer(&mut self, motion: &Motion) -> Result<Option<ControlCommand>, String> {
        let time = motion.time;
        if !time.is_finite() {
            return Err(format!("an estimate's time is {time}: it must be a number"));
        }
        if self.last == Some(time) {
            return Ok(None);
        }
        let body = Body::new(motion)?;
        let dt = self.last.map(|last| time - last).filter(|dt| *dt > 0.0 && *dt <= LONGEST_STEP);
        let sticks = self.sticks(time);
        let PilotSettings { max_speed, max_climb, max_descent, max_yaw_rate, .. } = self.settings;

        // Up is positive here, and a down is negative up.
        let climb = sticks.up * if sticks.up > 0.0 { max_climb } else { max_descent };
        let here = Height { down: body.position.z, moving: false };
        let before = dt.and(self.height).unwrap_or(here);
        let height = if climb != 0.0 {
            Height { down: before.down - climb * dt.unwrap_or(0.0), moving: true }
        } else if before.moving {
            here
        } else {
            before
        };

        let (sin, cos) = heading(body.attitude).sin_cos();
        let (forward, right) = (sticks.forward * max_speed, sticks.right * max_speed);
        let north = cos * forward - sin * right;
        let east = sin * forward + cos * right;
        let values = [north, east, height.down, sticks.turn * max_yaw_rate];
        self.height = Some(height);
        self.last = Some(time);
        Ok(Some(ControlCommand { time, mode: modes::VELOCITY_ALTITUDE_YAW_RATE, values, valid: true }))
    }

    /// What the pilot asks for at `time`: at rest if there is none. A controller not connected, or
    /// not heard for the timeout, is let go of for good: one heard before the world's clock
    /// started again is never believed again, though the clock runs on past when it came.
    fn sticks(&mut self, time: f64) -> Sticks {
        let Some((state, since)) = self.heard.as_mut() else { return Sticks::default() };
        let age = time - *since.get_or_insert(time);
        if !(state.connected && (0.0..=self.settings.timeout).contains(&age)) {
            self.heard = None;
            return Sticks::default();
        }
        let deadzone = self.settings.deadzone;
        let [right, down] = stick(state.left_x, state.left_y, deadzone);
        let [turn, _tilt] = stick(state.right_x, state.right_y, deadzone);
        let up = trigger(state.right_trigger, deadzone) - trigger(state.left_trigger, deadzone);
        // Up on a stick is a negative value, and means forward.
        Sticks { forward: -down, right, up, turn }
    }
}

/// Radians from north, positive to the right: the level direction of the body's front, as the
/// cascade takes its yaw. Pitched straight up or down the front has none; the right is then level,
/// and the heading is a quarter turn to the left of it, the way the body faced before it pitched.
fn heading(attitude: DQuat) -> f64 {
    let DMat3 { x_axis: front, y_axis: right, .. } = DMat3::from_quat(attitude);
    if front.x.hypot(front.y) >= 1e-6 { front.y.atan2(front.x) } else { (-right.x).atan2(right.y) }
}

/// A stick as x and y from −1 to 1, as the rig reads it: the dead zone is round, a stick no longer
/// than it is nothing, and the rest of its length is rescaled to run from 0 to 1, no more.
fn stick(x: i16, y: i16, deadzone: f64) -> [f64; 2] {
    let (x, y) = (unit(x), unit(y));
    let length = x.hypot(y);
    if length <= deadzone {
        return [0.0; 2];
    }
    let scale = (length.min(1.0) - deadzone) / (1.0 - deadzone) / length;
    [x * scale, y * scale]
}

/// A raw stick from −32768 to 32767 as −1 to 1.
fn unit(raw: i16) -> f64 {
    if raw < 0 { f64::from(raw) / 32768.0 } else { f64::from(raw) / 32767.0 }
}

/// A trigger from 0 to 32767 as 0 to 1, with the dead zone taken out as the rig takes it.
fn trigger(raw: i16, deadzone: f64) -> f64 {
    let value = f64::from(raw.max(0)) / 32767.0;
    if value <= deadzone { 0.0 } else { (value - deadzone) / (1.0 - deadzone) }
}
