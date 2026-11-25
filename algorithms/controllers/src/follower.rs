//! ROScopter's trajectory follower, as flightstack corrected it: what the first track's cascade
//! is told, from where a path manager says the vehicle should be.
//!
//! ```text
//! position, velocity ─▶ PID ─▶ + acceleration ─▶ − gravity ─▶ thrust ─▶ roll, pitch, thrust
//! yaw, yaw rate ──────▶ PID ─▶ + yaw rate ─────────────────────────────▶ body yaw rate
//! ```
//!
//! A PID on position along north, east and down, damped by how far the body's velocity is from
//! the trajectory's, plus the trajectory's acceleration, is the acceleration to make; less
//! gravity, what the thrust is to make. That is a roll and a pitch along the heading the body
//! has, and a thrust, as the cascade's `ACCELERATION_YAW_RATE` makes them. A PID on the heading,
//! damped by how far its rate is from the trajectory's, plus that rate, is how fast the heading
//! is to turn, which becomes a yaw rate about the body's own down. It sends the cascade the mode
//! `ATTITUDE_YAW_RATE_THRUST`.
//!
//! With `induced_drag`, the rotors' drag is fed forward: the acceleration to make has c·v more
//! along the trajectory's level velocity, c = `induced_drag`·g, and its jerk c times the level
//! acceleration (`position.rs`).
mod node;

pub use node::{FollowerNode, FollowerPorts};

use crate::cascade::nearest;
use crate::position::{self, Body, Ground, Position, against_drag, at_rest, check_ground, check_trajectory};
use crate::{Follows, Pid, PidGains};
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};
use triq_message_types::{ControlCommand, Motion, Trajectory, modes};

/// A trajectory follower's settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FollowerSettings {
    /// Kilograms.
    pub mass: f64,
    /// Metres per second squared.
    pub gravity: f64,
    /// From north, east and down position to the acceleration to make: m/s² per m, damped by
    /// the velocity error in m/s² per m/s.
    pub position: [PidGains; 3],
    /// From the heading to how fast it is to turn: rad/s per rad, damped by the error in that
    /// rate, per rad/s.
    pub yaw: PidGains,
    /// Metres: the most below the body that the down loop is asked to go to. A target further
    /// below is come down to at kp·`descent_window`/kd, faster than it moves by no more than that.
    pub descent_window: f64,
    /// The least of the thrust that is asked for upward, in g: more than 0, and no more than 1.
    pub min_lift: f64,
    /// Seconds a metre: the rotors' drag is their thrust times this times the speed across their
    /// discs, as the multirotor model's `induced_drag` is. 0 feeds no drag forward.
    pub induced_drag: f64,
    /// Seconds a trajectory is followed for, in the time of the motions it answers, unless a
    /// newer one comes. 0 follows it until a newer one comes.
    pub timeout: f64,
    /// The most lift, in g, that it asks of a vehicle the ground carries: told the vehicle has
    /// landed, it lets go once, for `settle_seconds` running, it has asked no more than this and the
    /// vehicle has been slower than `settle_speed`, in metres per second. No less than `min_lift`;
    /// and (1 − this)·`gravity`·`settle_seconds`, how fast a vehicle in the air asked for this
    /// falls in that time, must be more than `settle_speed`.
    pub grounded_lift: f64,
    pub settle_speed: f64,
    pub settle_seconds: f64,
}

impl Default for FollowerSettings {
    /// flightstack's `FollowerConfig` for its 3.5 kg quadcopter, with the loops held to what
    /// the cascade's default limits make.
    fn default() -> Self {
        let most = 60f64.to_radians();
        Self {
            mass: 3.5,
            gravity: 9.81,
            position: position::defaults(),
            // Held to the cascade's 60°/s of yaw rate.
            yaw: PidGains { kp: 2.0, ki: 0.0, kd: 1.0, tau: 0.05, min: Some(-most), max: Some(most) },
            // Half a metre: a target far below is come down to no faster than 4·0.5/3.5 = 0.57 m/s
            // more than it moves. Nothing here knows where the ground is, and a target is far below
            // when the path has run on without the vehicle, or its landing has ended without it:
            // on ROScopter's 3 m it came down, and touched, at 3.5 m/s. A planned descent is flown
            // by the trajectory's own velocity, which the window does not hold back.
            descent_window: 0.5,
            min_lift: 0.4,
            induced_drag: 0.0,
            timeout: 0.5,
            // As near the weight as a fall can still not be taken for the ground: in the air, 0.95 g
            // for a second is a fall of 0.49 m/s, five times the settle speed. Pressing a vehicle
            // onto the ground at the end of a landing asks 0.86 to 0.90 g as it touches, and less as
            // the landing goes on under the ground; at the landing's depth, 0.6 m under the resting
            // centre by default, 0.76 g, and 0.94 g with the estimate reading the vehicle 0.45 m low,
            // nearly the most a landing comes down to the ground with.
            grounded_lift: 0.95,
            // The path manager's: pressing the vehicle onto the ground through a landing, it has seen
            // the ground for as long as the path manager has watched the vehicle stand.
            settle_speed: 0.1,
            settle_seconds: 1.0,
        }
    }
}

impl FollowerSettings {
    /// Why these settings make no follower, if they do not.
    pub fn check(&self) -> Result<(), String> {
        position::check(self.mass, self.gravity, &self.position, self.descent_window)?;
        self.yaw.check().map_err(|problem| format!("yaw: {problem}"))?;
        if !(self.min_lift > 0.0 && self.min_lift <= 1.0) {
            return Err(format!("min_lift is {} g: it must be more than 0 and no more than 1", self.min_lift));
        }
        if !(self.induced_drag.is_finite() && self.induced_drag >= 0.0) {
            return Err(format!("induced_drag is {} s/m: it must be 0 or more", self.induced_drag));
        }
        if !(self.timeout.is_finite() && self.timeout >= 0.0) {
            return Err(format!("timeout is {} s: it must be 0 or more", self.timeout));
        }
        check_ground(self.gravity, self.min_lift, self.grounded_lift, self.settle_speed, self.settle_seconds)
    }
}

/// The loops of one vehicle's follower, the arithmetic after them, and what it sees of the ground.
#[derive(Debug, Clone, PartialEq)]
pub struct Follower {
    settings: FollowerSettings,
    position: Position,
    yaw: Pid,
    ground: Ground,
}

impl Follower {
    pub fn new(settings: FollowerSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self {
            position: Position::new(settings.position, settings.descent_window)?,
            yaw: Pid::new(settings.yaw)?,
            ground: Ground::new(settings.grounded_lift, settings.settle_speed, settings.settle_seconds),
            settings,
        })
    }

    /// Clear every loop: what each learned, and its history; and what it saw of the ground.
    pub fn reset(&mut self) {
        self.position.reset();
        self.yaw.reset();
        self.ground.reset();
    }

    /// What the cascade is to hold, for a body that moves as `motion` does, `dt` seconds after
    /// the last step, to follow `trajectory`. It has the motion's time.
    ///
    /// A step that cannot be taken is refused with the reason, and changes nothing: a number
    /// that is not finite, given or worked out, a body pitched straight up or down, which has
    /// no heading, or one on its side, which no thrust holds up.
    pub fn step(&mut self, motion: &Motion, trajectory: &Trajectory, dt: f64) -> Result<ControlCommand, String> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("dt is {dt} s: it must be more than 0"));
        }
        check_trajectory(trajectory)?;
        let trajectory = &against_drag(trajectory, self.settings.induced_drag, self.settings.gravity);
        let body = Body::new(motion)?;
        let DMat3 { x_axis: front, y_axis: right, z_axis: down } = DMat3::from_quat(body.attitude);
        let level = front.x.hypot(front.y);
        if level < 1e-6 {
            return Err("the body is pitched ±90°, where it has no heading".into());
        }
        if down.z.abs() < 1e-6 {
            return Err("the body is on its side: no thrust holds it up or lets it down".into());
        }
        // The heading, and how fast it turns: the front turns at ω_z·right − ω_y·down, and of that
        // the part across its level direction, over how long that is.
        let heading = front.y.atan2(front.x);
        let heading_rate = (body.rates.y * right.z + body.rates.z * down.z) / (level * level);

        let mut next = self.clone();
        let acceleration = next.position.step(body.position, body.velocity, trajectory, dt)?;
        let rate_error = Some(heading_rate - trajectory.yaw_rate);
        let heading_rate_asked =
            next.yaw.step(nearest(trajectory.yaw, heading), heading, rate_error, dt)? + trajectory.yaw_rate;

        // What the thrust is to make per unit of mass, with at least `min_lift` of it upward, and
        // how fast that changes: as the trajectory's acceleration does, with the drag's change fed
        // forward, but not upward while it is held there.
        let FollowerSettings { mass, gravity, min_lift, .. } = self.settings;
        let mut force = acceleration - gravity * DVec3::Z;
        let mut force_rate = DVec3::from_array(trajectory.jerk);
        if force.z > -min_lift * gravity {
            (force.z, force_rate.z) = (-min_lift * gravity, 0.0);
        }
        // Along the level front and right of the heading, and down, the body's down axis is to be
        // along −force. Yawed, then pitched and rolled, it is (sin θ cos φ, −sin φ, cos θ cos φ).
        let into_heading = DQuat::from_rotation_z(-heading);
        let down_asked = into_heading * -force;
        let roll = (-down_asked.y).atan2(down_asked.x.hypot(down_asked.z));
        let pitch = down_asked.x.atan2(down_asked.z);
        // How fast that pitch changes: as the force does, and as the heading turns under it.
        let down_asked_rate =
            into_heading * -force_rate + heading_rate_asked * DVec3::new(down_asked.y, -down_asked.x, 0.0);
        let (forward, upward) = (down_asked.x, down_asked.z);
        let pitch_rate =
            (upward * down_asked_rate.x - forward * down_asked_rate.z) / (forward * forward + upward * upward);
        // Of the rates of yaw, then pitch, then roll, the part about the body's own down.
        let yaw_rate = heading_rate_asked * pitch.cos() * roll.cos() - pitch_rate * roll.sin();
        // The thrust that makes the upward part at the tilt the body has now: all of it once the
        // body has the tilt asked for. Upside down, none.
        let thrust = (mass * -force.z / down.z).max(0.0);

        let values = [roll, pitch, yaw_rate, thrust];
        if !values.iter().all(|value| value.is_finite()) {
            return Err(format!("roll, pitch, yaw rate and thrust are {values:?}: each must be a number"));
        }
        next.ground.step(motion.time, -force.z / gravity, body.velocity);
        *self = next;
        Ok(ControlCommand { time: motion.time, mode: modes::ATTITUDE_YAW_RATE_THRUST, values, valid: true })
    }
}

/// Told it has landed, it follows that until it sees the ground carry the vehicle, and then tells
/// the cascade there is nothing to hold. When its trajectories stop coming, it holds the last one's
/// place and yaw, at rest.
impl Follows for Follower {
    type Told = Trajectory;
    type Answer = ControlCommand;
    const HOLDS: &'static str = "the place and yaw it was told last, at rest";

    fn start_again(&mut self) {
        self.reset();
    }

    fn sees_it_is_over(&self) -> bool {
        self.ground.carries()
    }

    fn follow(&mut self, motion: &Motion, trajectory: &Trajectory, dt: f64) -> Result<ControlCommand, String> {
        self.step(motion, trajectory, dt)
    }

    fn hold(&self, _motion: &Motion, last: &Trajectory) -> Trajectory {
        at_rest(last)
    }

    fn farewell(time: f64) -> Option<ControlCommand> {
        Some(ControlCommand { time, valid: false, ..ControlCommand::default() })
    }
}
