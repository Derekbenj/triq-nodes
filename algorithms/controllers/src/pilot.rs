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
//! Let go of the left stick, it takes a place to stop at, and asks for a velocity toward it
//! (below, [`STOPPING`]), until the stick moves again. Asked for no velocity, the vehicle would
//! go on: the cascade's velocity loops hold the rotors' drag with what they have learned, and
//! unlearn it only as the vehicle goes, some 15 m after a long flight at 3 m/s.
//!
//! Until it has heard a controller that is connected it sends nothing, so that a vehicle on the
//! ground stays still and one something else flies stays that one's. From then on it answers
//! every estimate: a controller that says it is not connected, or is not heard for `timeout`
//! seconds of the estimates' time, is no pilot, and is taken as one whose sticks are let go. A
//! vehicle in the air is not left to fall: one that heard nothing would stop its rotors.
//!
//! What it holds, the height and the place, it holds only while something hears it. Its commands
//! heard by nothing, it takes them afresh at the next estimate: wired late, or again, it holds
//! the vehicle where it is then, not where it was when it last was heard.
mod node;

pub use node::{PilotNode, PilotPorts};

use crate::following::LONGEST_STEP;
use crate::position::Body;
use glam::{DMat3, DQuat, DVec2};
use serde::{Deserialize, Serialize};
use triq_message_types::{ControlCommand, Motion, XboxState, modes};

/// Per second: let go of the left stick, it asks for this times how far the place to stop at is
/// from where the vehicle will be [`LOOKING_AHEAD`] on, at the velocity it has, no faster over the
/// ground than `max_speed`, the way that points. So an estimate that jumps away from the place, as
/// one may when a fix comes back, brings the vehicle back no faster than the stick could fly it.
///
/// The place is taken where that asks for the velocity the vehicle has as it is let go, so that
/// nothing jumps: `1/STOPPING + LOOKING_AHEAD` of that velocity on, 4/3 s of it. The two are
/// chosen for the cascade on its defaults. Its north and east velocity loops hold the rotors' drag
/// in their integrals, at 0.01 g per metre of velocity error integrated: after a long flight at v,
/// c·v/(g·0.01) = 5 s times v. To unlearn that, the integral of what the vehicle is asked less
/// what it does must come to −5 s·v. Asked as here, that integral is −k∫(p − place) dt less
/// (1 + kτ) times the way it goes, (1/k + τ)·v; with k = 3/s and τ = 1 s that is 5.3 s·v, so the
/// vehicle need never pass the place, and it stops 4/3 s of its speed on: 4 m from 3 m/s.
///
/// The two go with the cascade's default north and east velocity loops, 0.1 g per m/s, 0.01 g per
/// metre and less 0.1 g per m/s², on the reference vehicle: a cascade tuned otherwise needs them
/// chosen again. Of k at 0.5, 1, 1.5, 2 and 3/s, each with τ at 0, 0.5, 1, 1.5 and 2 s, flown from
/// 1, 2 and 3 m/s held for 30 s and for 2 s, only k = 2/s and 3/s with τ = 1 s stopped within 8 s,
/// no more than 5/3 s of the speed on and no more than half a metre back, every time; 3/s has the
/// margin (4.1 m, 0.26 m and 3.2 s from 3 m/s, against 4.8 m, 0.44 m and 3.6 s).
const STOPPING: f64 = 3.0;
/// Seconds: see [`STOPPING`].
const LOOKING_AHEAD: f64 = 1.0;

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
    /// The controller's newest state, until it is let go of.
    controller: Option<Heard>,
    /// Whether a connected controller has been heard: until one is, it says nothing.
    flown: bool,
    /// The time of the last estimate taken.
    last: Option<f64>,
    /// The height it holds, while something hears it.
    height: Option<Height>,
    /// Where it stops, north and east, once the left stick is let go, while something hears it.
    place: Option<DVec2>,
}

/// A controller's state, and the time of the first estimate after it came, which its age is
/// counted from.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Heard {
    state: XboxState,
    since: Option<f64>,
}

/// The height held, as a down in metres, and whether the triggers moved it at the last estimate.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Height {
    down: f64,
    moving: bool,
}

/// What a pilot asks for, each from −1 to 1 with the dead zone taken out.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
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
        Ok(Self { settings, controller: None, flown: false, last: None, height: None, place: None })
    }

    /// Take `settings` from the next estimate on, keeping what it holds and what it heard; or why
    /// they make no commander, changing nothing.
    pub fn set_settings(&mut self, settings: PilotSettings) -> Result<(), String> {
        settings.check()?;
        self.settings = settings;
        Ok(())
    }

    /// Take `state` as the controller's from the next estimate on, in place of anything older.
    pub fn hear(&mut self, state: XboxState) {
        self.controller = Some(Heard { state, since: None });
        self.flown |= state.connected;
    }

    /// Nothing heard the last command: hold nothing, and take the height and the place afresh at
    /// the next estimate.
    pub fn unheard(&mut self) {
        self.height = None;
        self.place = None;
    }

    /// What the cascade is to fly, for a vehicle that moves as `motion` does: it has the motion's
    /// time. None for an estimate of the same moment as the last, and before a connected
    /// controller has been heard.
    ///
    /// The first estimate, time that goes back (the world started again) and a gap of more than
    /// [`LONGEST_STEP`] take the height and the place afresh, where the vehicle is. An estimate
    /// with a number that is not one, or an attitude that is no rotation, is refused with the
    /// reason, and changes nothing.
    pub fn answer(&mut self, motion: &Motion) -> Result<Option<ControlCommand>, String> {
        let time = motion.time;
        if !time.is_finite() {
            return Err(format!("an estimate's time is {time}: it must be a number"));
        }
        if self.last == Some(time) {
            return Ok(None);
        }
        let body = Body::new(motion)?;
        // Nothing is refused from here on.
        let dt = self.last.map(|last| time - last).filter(|dt| *dt > 0.0 && *dt <= LONGEST_STEP);
        self.last = Some(time);
        if dt.is_none() {
            self.unheard();
        }
        if !self.flown {
            return Ok(None);
        }
        let sticks = self.believed(time).map_or_else(Sticks::default, |state| read(&state, self.settings.deadzone));
        let down = self.hold_height(sticks.up, body.position.z, dt.unwrap_or(0.0));
        let [north, east] = self.level_velocity(&sticks, &body).to_array();
        let values = [north, east, down, sticks.turn * self.settings.max_yaw_rate];
        Ok(Some(ControlCommand { time, mode: modes::VELOCITY_ALTITUDE_YAW_RATE, values, valid: true }))
    }

    /// Whether a pilot asks for anything at `time`: a controller that is believed then has a
    /// stick or a trigger out of its dead zone. What is read as nothing is not asking: the
    /// right stick's up and down, and both triggers as far as each other.
    pub fn asks(&mut self, time: f64) -> bool {
        self.believed(time).is_some_and(|state| read(&state, self.settings.deadzone) != Sticks::default())
    }

    /// The controller's state at `time`, if it is believed: connected, and no more than `timeout`
    /// old. One that is not is let go of for good, so that one heard before the world's clock
    /// started again is never believed again, though the clock runs on past when it came.
    fn believed(&mut self, time: f64) -> Option<XboxState> {
        let heard = self.controller.as_mut()?;
        let age = time - *heard.since.get_or_insert(time);
        if heard.state.connected && (0.0..=self.settings.timeout).contains(&age) {
            return Some(heard.state);
        }
        self.controller = None;
        None
    }

    /// The down to hold, for a vehicle at `down`, `dt` seconds after the last estimate, the
    /// triggers asking for `up` of their most.
    fn hold_height(&mut self, up: f64, down: f64, dt: f64) -> f64 {
        // Metres a second up: the right trigger's share of the most climb, or the left's of the
        // most descent.
        let climb = if up > 0.0 { up * self.settings.max_climb } else { up * self.settings.max_descent };
        let height = match self.height {
            // The triggers move what it holds, up by the climb: a down is less.
            Some(held) if climb != 0.0 => Height { down: held.down - climb * dt, moving: true },
            // Let be, it is held.
            Some(held) if !held.moving => held,
            // Nothing held, or the triggers just let go: where the vehicle is.
            _ => Height { down, moving: false },
        };
        self.height = Some(height);
        height.down
    }

    /// North and east, the velocity to ask for: the left stick's, turned by the heading; or, let
    /// go, toward the place to stop at, no faster than the stick's most.
    fn level_velocity(&mut self, sticks: &Sticks, body: &Body) -> DVec2 {
        let (here, going) = (body.position.truncate(), body.velocity.truncate());
        if sticks.forward == 0.0 && sticks.right == 0.0 {
            let place = *self.place.get_or_insert(here + (1.0 / STOPPING + LOOKING_AHEAD) * going);
            let toward = STOPPING * (place - (here + LOOKING_AHEAD * going));
            return toward.clamp_length_max(self.settings.max_speed);
        }
        self.place = None;
        let (sin, cos) = heading(body.attitude).sin_cos();
        let (forward, right) = (sticks.forward * self.settings.max_speed, sticks.right * self.settings.max_speed);
        DVec2::new(cos * forward - sin * right, sin * forward + cos * right)
    }
}

/// What `state` asks for, read as the rig reads a controller.
fn read(state: &XboxState, deadzone: f64) -> Sticks {
    let [right, down] = stick(state.left_x, state.left_y, deadzone);
    let [turn, _tilt] = stick(state.right_x, state.right_y, deadzone);
    let up = trigger(state.right_trigger, deadzone) - trigger(state.left_trigger, deadzone);
    // Up on a stick is a negative value, and means forward.
    Sticks { forward: -down, right, up, turn }
}

/// Radians from north, positive to the right: the level direction of the body's front, as the
/// cascade takes its yaw. Pitched straight up or down the front has none, and the right axis,
/// square to it, is level: the heading is then a quarter turn to the left of the right axis. For a
/// body that only pitched, that is the way it faced before; a roll as well turns its right about
/// the vertical front, and the heading with it.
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
