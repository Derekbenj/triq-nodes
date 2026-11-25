//! A multirotor is differentially flat: from where it is to be, smooth through snap, and which
//! way it is to face, the attitude, the body rates and the angular acceleration that fly it
//! follow exactly. This is the second track's follower: it sends that, from the trajectory
//! alone, as an [`AttitudeCommand`]'s `reference`, and as its `attitude` and `thrust` the same
//! construction of the acceleration corrected for where the body is, by the position loops the
//! trajectory follower has.
//!
//! The construction has no Euler angles in it. With `a` the acceleration, the force balance per
//! unit of mass is a = g·down − (T/m)·b, with b the body's down axis, so (T/m)·b = g·down − a:
//! the body's down axis is along g·down − a, and the thrust is m times its length. The right axis
//! is along down × heading, square to both; the front completes them, right × down. So the front
//! is as near the heading as a direction square to the down axis can be (Mellinger and Kumar,
//! 2011). Their derivatives come of jerk, snap, the yaw rate and the yaw acceleration by the
//! product rule, and the rates are how the axes turn into each other: about the front the right
//! turns toward down, ω_x = ẏ·z, about the right ω_y = ż·x, and about down ω_z = ẋ·y. The
//! angular acceleration is their derivatives, ω̇_x = ÿ·z + ẏ·ż and so on round.
//!
//! It is singular where g·down − a is nothing, free fall, which gives the thrust no direction,
//! and where it lies along the heading, which leaves the front no direction square to it nearer
//! the heading than any other: a body pitched a quarter turn along its heading. There it
//! refuses, and sends nothing. Near them the rates grow as one over the thrust, and as one over
//! the sine of the angle between the down axis and the heading. So a loop is flown with its
//! heading square to it: one along its heading passes through the thrust along the heading, where
//! the attitude turns a half turn about down at once.
//!
//! A vehicle is one of two kinds, as `max_tilt` says.
//!
//! - **Kept upright**, with a tilt limit, the default. Whatever the trajectory asks, the vehicle is
//!   kept upright and given what it can make: the trajectory's own force is floored at `min_lift`
//!   g upward before the reference is built, so the reference is an attitude the vehicle can hold
//!   and turns at rates it can make, which grow as one over the thrust. While the floor holds,
//!   the reference's rates and angular acceleration are the floored force's: the upward parts of
//!   the jerk and the snap do not reach them, and where the floor comes and goes they step.
//!   Nothing is refused for asking too little thrust: the body keeps its least lift, falls
//!   behind, and catches up when the trajectory slows. A trajectory whose own force does not
//!   point up is refused, by name.
//! - **Flown as told**, with `max_tilt` null, for a vehicle meant to turn over. The reference is the
//!   trajectory's own, unfloored, so that a loop's attitude never jumps where its thrust passes
//!   level, and a trajectory asking for less thrust than `min_lift` of the weight is refused, by
//!   name: such a vehicle must be given what it can fly.
//!
//! What it aims at now is the trajectory's acceleration corrected for where the body is. Where
//! the trajectory's own thrust points up, at least `min_lift` g of the corrected force is kept
//! upward, so a body that has fallen behind is never told to turn over to catch up; only a
//! trajectory whose own thrust points down turns the body over. With `max_tilt`, a corrected
//! force that leans further keeps its upward part and is shortened across, and the frame is
//! built from it and the trajectory's yaw, so the heading is the one asked for. The reference of a
//! trajectory that leans past the limit is the trajectory's.
//!
//! With `induced_drag`, the rotors' drag is fed forward into both: the trajectory is flown as if
//! its acceleration had c·v more along its level velocity, c = `induced_drag`·g, its jerk c times
//! the level acceleration and its snap c times the level jerk (`position.rs`), so the reference's
//! rates and angular acceleration are those of the attitude that leans into the drag. That is
//! the flatness of a multirotor with rotor drag of Faessler, Franchi and Scaramuzza (2018), for
//! drag the same across both axes of the discs and none along the thrust, taken at hover and
//! level: `position.rs` says what that leaves out.
mod node;

pub use node::{FlatnessNode, FlatnessPorts};

use crate::position::{self, Body, Ground, Position, against_drag, at_rest, check_ground, check_trajectory};
use crate::{Follows, PidGains};
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;
use triq_message_types::{AttitudeCommand, AttitudeReference, Motion, Trajectory};

/// A flatness follower's settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FlatnessSettings {
    /// Kilograms.
    pub mass: f64,
    /// Metres per second squared.
    pub gravity: f64,
    /// From north, east and down position to the acceleration to make: m/s² per m, damped by
    /// the velocity error in m/s² per m/s.
    pub position: [PidGains; 3],
    /// Metres: the most below the body that the down loop is asked to go to. A target further
    /// below is come down to at kp·`descent_window`/kd, faster than it moves by no more than that.
    pub descent_window: f64,
    /// The least lift asked for, upward, in g, of the vehicle's weight: its least thrust over its
    /// weight. More than 0, and no more than 1.
    pub min_lift: f64,
    /// Seconds a metre: the rotors' drag is their thrust times this times the speed across their
    /// discs, as the multirotor model's `induced_drag` is. 0 feeds no drag forward.
    pub induced_drag: f64,
    /// Radians: the most the corrected force may lean from upright, from more than 0 to less than
    /// π/2: the vehicle is kept upright. None is no limit, for a vehicle meant to turn over,
    /// which is flown as told.
    pub max_tilt: Option<f64>,
    /// Seconds a trajectory is followed for, in the time of the motions it answers, unless a
    /// newer one comes. 0 follows it until a newer one comes.
    pub timeout: f64,
    /// As the trajectory follower's: told the vehicle has landed, it lets go once it sees the ground
    /// carry it, having asked no more than `grounded_lift` g of a vehicle slower than `settle_speed`
    /// for `settle_seconds` running.
    pub grounded_lift: f64,
    pub settle_speed: f64,
    pub settle_seconds: f64,
}

impl Default for FlatnessSettings {
    /// The trajectory follower's, for the same vehicle, and the quaternion controller's tilt
    /// limit; its least lift is the controller's least thrust over the weight, 0.4 of the throttle
    /// where 0.65 hovers.
    fn default() -> Self {
        Self {
            mass: 3.5,
            gravity: 9.81,
            position: position::defaults(),
            // As the trajectory follower's, and for its reason.
            descent_window: 0.5,
            min_lift: 0.4 / 0.65,
            max_tilt: Some(25f64.to_radians()),
            induced_drag: 0.0,
            timeout: 0.5,
            grounded_lift: 0.95,
            settle_speed: 0.1,
            settle_seconds: 1.0,
        }
    }
}

impl FlatnessSettings {
    /// Why these settings make no follower, if they do not.
    pub fn check(&self) -> Result<(), String> {
        position::check(self.mass, self.gravity, &self.position, self.descent_window)?;
        if !(self.min_lift > 0.0 && self.min_lift <= 1.0) {
            return Err(format!("min_lift is {} g: it must be more than 0 and no more than 1", self.min_lift));
        }
        if let Some(tilt) = self.max_tilt
            && !(tilt > 0.0 && tilt < FRAC_PI_2)
        {
            return Err(format!("max_tilt is {tilt} rad: it must be more than 0 and less than π/2, or null"));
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

/// The attitude, rates, angular acceleration and thrust that fly `trajectory` exactly, for a
/// vehicle of `mass` under `gravity`; or why there are none.
pub fn attitude_reference(trajectory: &Trajectory, mass: f64, gravity: f64) -> Result<AttitudeReference, String> {
    check_trajectory(trajectory)?;
    let Trajectory { acceleration, jerk, snap, yaw, yaw_rate, yaw_acceleration, .. } = *trajectory;
    let force = Changing {
        now: gravity * DVec3::Z - DVec3::from_array(acceleration),
        rate: -DVec3::from_array(jerk),
        acceleration: -DVec3::from_array(snap),
    };
    let Some(down) = force.unit(1e-6 * gravity) else {
        return Err(format!("the trajectory falls freely, at {acceleration:?} m/s²: the thrust has no direction"));
    };
    let (sin, cos) = yaw.sin_cos();
    let (ahead, aside) = (DVec3::new(cos, sin, 0.0), DVec3::new(-sin, cos, 0.0));
    // The heading's second derivative is ψ̈ aside − ψ̇² ahead. Crossed with down, the second part is
    // along down × heading itself, and making that unit length takes away exactly what is along
    // it: only the part of ü square to u reaches ü of u = v/|v|. So it is left out.
    let heading = Changing { now: ahead, rate: yaw_rate * aside, acceleration: yaw_acceleration * aside };
    let Some(right) = down.cross(heading).unit(1e-6) else {
        return Err(format!(
            "the thrust for {acceleration:?} m/s² is along the heading {yaw} rad: the front has no direction"
        ));
    };
    let front = right.cross(down);
    // About each axis, how fast the next turns toward the one after, and how fast that changes.
    let (p, p_rate) = right.turning(down);
    let (q, q_rate) = down.turning(front);
    let (r, r_rate) = front.turning(right);
    let attitude = DQuat::from_mat3(&DMat3::from_cols(front.now, right.now, down.now));
    let reference = AttitudeReference {
        attitude: attitude.to_array(),
        rates: [p, q, r],
        angular_acceleration: [p_rate, q_rate, r_rate],
        thrust: mass * force.now.length(),
    };
    let AttitudeReference { attitude, rates, angular_acceleration, thrust } = reference;
    if !attitude.iter().chain(&rates).chain(&angular_acceleration).chain([&thrust]).all(|value| value.is_finite()) {
        return Err(format!("the attitude for {trajectory:?} is {reference:?}: each must be a number"));
    }
    Ok(reference)
}

/// A vector, how fast it changes, and how fast that changes.
#[derive(Debug, Clone, Copy)]
struct Changing {
    now: DVec3,
    rate: DVec3,
    acceleration: DVec3,
}

impl Changing {
    /// Of length 1, along this; none if this is no longer than `least`. With n = |v| and u = v/n,
    /// v = n·u gives u̇ = (v̇ − ṅu)/n and ü = (v̈ − 2ṅu̇ − n̈u)/n, where ṅ = u·v̇ and
    /// n̈ = (|v̇|² − ṅ²)/n + u·v̈.
    fn unit(self, least: f64) -> Option<Self> {
        let length = self.now.length();
        if !(length > least && length.is_finite()) {
            return None;
        }
        let now = self.now / length;
        let lengthening = now.dot(self.rate);
        let rate = (self.rate - lengthening * now) / length;
        let lengthening_rate =
            (self.rate.length_squared() - lengthening * lengthening) / length + now.dot(self.acceleration);
        let acceleration = (self.acceleration - 2.0 * lengthening * rate - lengthening_rate * now) / length;
        Some(Self { now, rate, acceleration })
    }

    /// This × `other`, by the product rule.
    fn cross(self, other: Self) -> Self {
        Self {
            now: self.now.cross(other.now),
            rate: self.rate.cross(other.now) + self.now.cross(other.rate),
            acceleration: self.acceleration.cross(other.now)
                + 2.0 * self.rate.cross(other.rate)
                + self.now.cross(other.acceleration),
        }
    }

    /// How fast this, an axis, turns toward `other`, an axis square to it, and how fast that
    /// changes: u̇·w, and ü·w + u̇·ẇ.
    fn turning(self, other: Self) -> (f64, f64) {
        (self.rate.dot(other.now), self.acceleration.dot(other.now) + self.rate.dot(other.rate))
    }
}

/// The position loops of one vehicle's flatness follower, the construction after them, and what
/// it sees of the ground.
#[derive(Debug, Clone, PartialEq)]
pub struct FlatnessFollower {
    settings: FlatnessSettings,
    position: Position,
    ground: Ground,
}

impl FlatnessFollower {
    pub fn new(settings: FlatnessSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self {
            position: Position::new(settings.position, settings.descent_window)?,
            ground: Ground::new(settings.grounded_lift, settings.settle_speed, settings.settle_seconds),
            settings,
        })
    }

    /// Clear every loop: what each learned, and its history; and what it saw of the ground.
    pub fn reset(&mut self) {
        self.position.reset();
        self.ground.reset();
    }

    /// What the quaternion controller is to hold, for a body that moves as `motion` does, `dt`
    /// seconds after the last step, to follow `trajectory`. It has the motion's time.
    ///
    /// A step that cannot be taken is refused with the reason, and changes nothing: a number
    /// that is not finite, given or worked out, or a trajectory or a correction of it that is
    /// singular.
    pub fn step(&mut self, motion: &Motion, trajectory: &Trajectory, dt: f64) -> Result<AttitudeCommand, String> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("dt is {dt} s: it must be more than 0"));
        }
        let FlatnessSettings { mass, gravity, min_lift, max_tilt, induced_drag, .. } = self.settings;
        check_trajectory(trajectory)?;
        let trajectory = &against_drag(trajectory, induced_drag, gravity);
        // The force per unit of mass the thrust is to make, along the body's down axis: its z is
        // how much of it is upward.
        let asked = gravity * DVec3::Z - DVec3::from_array(trajectory.acceleration);
        let least = min_lift * gravity;
        let nominal = if max_tilt.is_some() {
            if asked.z <= 0.0 {
                return Err(format!(
                    "the trajectory's thrust does not point up, at {:?} m/s²: with max_tilt it cannot be \
                     flown; a vehicle meant to turn over has max_tilt null",
                    trajectory.acceleration
                ));
            }
            attitude_reference(&lifted(trajectory, least, gravity), mass, gravity)?
        } else {
            if asked.length() < least {
                return Err(format!(
                    "the trajectory asks for {} m/s² of thrust, less than the vehicle's least, min_lift {min_lift} g",
                    asked.length()
                ));
            }
            attitude_reference(trajectory, mass, gravity)?
        };
        let body = Body::new(motion)?;
        let mut next = self.clone();
        let acceleration = next.position.step(body.position, body.velocity, trajectory, dt)?;
        let mut force = gravity * DVec3::Z - acceleration;
        if asked.z > 0.0 {
            force.z = force.z.max(least);
            // Upward, as it now is, it may lean no further than the limit.
            if let Some(most) = max_tilt {
                let (across, upward) = (force.truncate(), force.z);
                let room = upward * most.tan();
                if across.length() > room {
                    force = (across * (room / across.length())).extend(upward);
                }
            }
        }
        // The same construction, of that force, and of nothing of how it changes: the correction is
        // not smooth, and nothing is fed forward from it.
        let corrected = Trajectory {
            acceleration: (gravity * DVec3::Z - force).to_array(),
            yaw: trajectory.yaw,
            ..Trajectory::default()
        };
        let AttitudeReference { attitude, thrust, .. } = attitude_reference(&corrected, mass, gravity)?;
        next.ground.step(motion.time, force.z / gravity, body.velocity);
        *self = next;
        Ok(AttitudeCommand { time: motion.time, reference: nominal, attitude, thrust, valid: true })
    }
}

/// Told it has landed, it follows that until it sees the ground carry the vehicle, and then tells
/// the quaternion controller there is nothing to hold. When its trajectories stop coming, it holds
/// the last one's place and yaw, at rest.
impl Follows for FlatnessFollower {
    type Told = Trajectory;
    type Answer = AttitudeCommand;
    const HOLDS: &'static str = "the place and yaw it was told last, at rest";

    fn start_again(&mut self) {
        self.reset();
    }

    fn sees_it_is_over(&self) -> bool {
        self.ground.carries()
    }

    fn follow(&mut self, motion: &Motion, trajectory: &Trajectory, dt: f64) -> Result<AttitudeCommand, String> {
        self.step(motion, trajectory, dt)
    }

    fn hold(&self, _motion: &Motion, last: &Trajectory) -> Trajectory {
        at_rest(last)
    }

    fn farewell(time: f64) -> Option<AttitudeCommand> {
        Some(AttitudeCommand { time, valid: false, ..AttitudeCommand::default() })
    }
}

/// `trajectory`, with at least `least` per unit of mass of its thrust upward: where it asks for
/// less, its acceleration down is held to g − `least`, and its jerk and snap down are none.
fn lifted(trajectory: &Trajectory, least: f64, gravity: f64) -> Trajectory {
    let mut lifted = *trajectory;
    let most_down = gravity - least;
    if lifted.acceleration[2] > most_down {
        (lifted.acceleration[2], lifted.jerk[2], lifted.snap[2]) = (most_down, 0.0, 0.0);
    }
    lifted
}
