//! What both followers share: the loops from where a trajectory is to the acceleration to make,
//! whether the ground carries the vehicle, the rotors' drag fed forward, and what they need of a
//! motion and a trajectory.
use crate::quaternion::rotation;
use crate::{Pid, PidGains};
use glam::{DQuat, DVec3};
use triq_message_types::{Motion, Trajectory};

/// flightstack's `FollowerConfig` loops, from north, east and down position to acceleration in
/// m/s² per m, each held, as the cascade holds its velocity loops, to what the reference
/// vehicle's limits make level under 9.81 m/s²: its 25° of tilt, 9.81·tan 25° = 4.57 m/s² either
/// way across, and its throttle from 0.4 to 0.85 where 0.65 hovers, from 9.81·(1 − 0.85/0.65) =
/// −3.02 to 9.81·(1 − 0.4/0.65) = 3.77 m/s² down. Plain numbers: a follower told another gravity,
/// or flying a vehicle with other limits, gives its loops its own.
pub(crate) fn defaults() -> [PidGains; 3] {
    let pid = |kp, ki, kd, min, max| PidGains { kp, ki, kd, tau: 0.05, min: Some(min), max: Some(max) };
    [pid(1.5, 0.01, 1.0, -4.57, 4.57), pid(1.5, 0.01, 1.0, -4.57, 4.57), pid(4.0, 0.05, 3.5, -3.02, 3.77)]
}

/// Why a vehicle, its position loops and its window make no follower, if they do not.
pub(crate) fn check(mass: f64, gravity: f64, position: &[PidGains; 3], descent_window: f64) -> Result<(), String> {
    let positive = |value: f64| value.is_finite() && value > 0.0;
    if !positive(mass) || !positive(gravity) || !(mass * gravity).is_finite() {
        return Err(format!("mass is {mass} kg and gravity {gravity} m/s²: each must be more than 0"));
    }
    for (axis, gains) in position.iter().enumerate() {
        gains.check().map_err(|problem| format!("position[{axis}]: {problem}"))?;
    }
    if !(descent_window.is_finite() && descent_window >= 0.0) {
        return Err(format!("descent_window is {descent_window} m: it must be 0 or more"));
    }
    Ok(())
}

/// Why a follower of `min_lift` under `gravity` could not tell the ground from the air with these
/// settings, if it could not. In the air, asked for no more than `grounded_lift` g for
/// `settle_seconds`, a vehicle falls at least (1 − `grounded_lift`)·`gravity`·`settle_seconds`: that
/// must be faster than `settle_speed`, so that it is not taken for one the ground carries.
pub(crate) fn check_ground(
    gravity: f64,
    min_lift: f64,
    grounded_lift: f64,
    settle_speed: f64,
    settle_seconds: f64,
) -> Result<(), String> {
    if grounded_lift.is_nan() || grounded_lift < min_lift {
        return Err(format!(
            "grounded_lift is {grounded_lift} g: it must be no less than min_lift, {min_lift} g, which it never asks less than"
        ));
    }
    if !(settle_speed.is_finite() && settle_speed > 0.0) {
        return Err(format!("settle_speed is {settle_speed} m/s: it must be more than 0"));
    }
    if !(settle_seconds.is_finite() && settle_seconds >= 0.0) {
        return Err(format!("settle_seconds is {settle_seconds} s: it must be 0 or more"));
    }
    let fall = (1.0 - grounded_lift) * gravity * settle_seconds;
    if fall.is_nan() || fall <= settle_speed {
        return Err(format!(
            "grounded_lift is {grounded_lift} g, settle_seconds {settle_seconds} s and settle_speed {settle_speed} m/s: \
             in the air that lift for that long is a fall of {fall} m/s at least, no faster than that speed, and could \
             be taken for the ground"
        ));
    }
    Ok(())
}

/// Whether the ground carries the vehicle, as a follower sees for itself: at every step for
/// `settle_seconds` running, the lift it asked was no more than `grounded_lift` g, and the vehicle
/// was slower than `settle_speed`. On the ground the follower of a landing presses the vehicle onto
/// it, asking less than the weight, and the vehicle stays still; in the air, less lift than the
/// weight for that long is a fall faster than that.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Ground {
    grounded_lift: f64,
    settle_speed: f64,
    settle_seconds: f64,
    /// The time of the first step of those since that it has been so.
    since: Option<f64>,
    /// It has been so for `settle_seconds`, at the last step.
    carries: bool,
}

impl Ground {
    pub(crate) fn new(grounded_lift: f64, settle_speed: f64, settle_seconds: f64) -> Self {
        Self { grounded_lift, settle_speed, settle_seconds, since: None, carries: false }
    }

    /// Forget what it saw.
    pub(crate) fn reset(&mut self) {
        (self.since, self.carries) = (None, false);
    }

    /// What it sees at the step at `time`, for a vehicle going at `velocity` asked for `lift` g.
    pub(crate) fn step(&mut self, time: f64, lift: f64, velocity: DVec3) {
        if lift <= self.grounded_lift && velocity.length() < self.settle_speed {
            let since = *self.since.get_or_insert(time);
            self.carries = time - since >= self.settle_seconds;
        } else {
            self.reset();
        }
    }

    pub(crate) fn carries(&self) -> bool {
        self.carries
    }
}

/// The loops from where a trajectory is to the acceleration to make, and what they remember.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Position {
    loops: [Pid; 3],
    /// Metres: how far below the body the down loop's target may be.
    descent_window: f64,
}

impl Position {
    pub(crate) fn new(gains: [PidGains; 3], descent_window: f64) -> Result<Self, String> {
        Ok(Self { loops: [Pid::new(gains[0])?, Pid::new(gains[1])?, Pid::new(gains[2])?], descent_window })
    }

    pub(crate) fn reset(&mut self) {
        self.loops.iter_mut().for_each(Pid::reset);
    }

    /// The acceleration to make, along the world's axes in m/s², for a body at `position` going
    /// at `velocity`: each loop's correction, damped by how far the body's velocity is from the
    /// trajectory's, and the trajectory's own acceleration. A target more than the window below
    /// the body is taken as that far below: the down loop then asks for no more than its kp
    /// times the window, which its damping holds to a descent kp·window/kd faster than the
    /// trajectory's.
    pub(crate) fn step(
        &mut self,
        position: DVec3,
        velocity: DVec3,
        trajectory: &Trajectory,
        dt: f64,
    ) -> Result<DVec3, String> {
        let mut target = DVec3::from_array(trajectory.position);
        target.z = target.z.min(position.z + self.descent_window);
        let error_rate = velocity - DVec3::from_array(trajectory.velocity);
        let mut correction = DVec3::ZERO;
        for (axis, loop_) in self.loops.iter_mut().enumerate() {
            correction[axis] = loop_.step(target[axis], position[axis], Some(error_rate[axis]), dt)?;
        }
        Ok(correction + DVec3::from_array(trajectory.acceleration))
    }
}

/// What a follower needs of a motion, each number checked.
pub(crate) struct Body {
    pub(crate) position: DVec3,
    pub(crate) velocity: DVec3,
    pub(crate) attitude: DQuat,
    /// About the body's front, right and down.
    pub(crate) rates: DVec3,
}

impl Body {
    pub(crate) fn new(motion: &Motion) -> Result<Self, String> {
        let Motion { time, position, velocity, attitude, rates, .. } = *motion;
        let mut numbers = [time].into_iter().chain(position).chain(velocity).chain(rates);
        if !numbers.all(f64::is_finite) {
            return Err(format!("the motion is {motion:?}: each of its numbers must be finite"));
        }
        Ok(Self {
            position: DVec3::from_array(position),
            velocity: DVec3::from_array(velocity),
            attitude: rotation("the body's attitude", attitude)?,
            rates: DVec3::from_array(rates),
        })
    }
}

/// Why `trajectory` cannot be followed, if any of its numbers is not one.
pub(crate) fn check_trajectory(trajectory: &Trajectory) -> Result<(), String> {
    let Trajectory { position, velocity, acceleration, jerk, snap, yaw, yaw_rate, yaw_acceleration, .. } = *trajectory;
    let mut numbers = position.into_iter().chain(velocity).chain(acceleration).chain(jerk).chain(snap).chain([
        yaw,
        yaw_rate,
        yaw_acceleration,
    ]);
    if !numbers.all(f64::is_finite) {
        return Err(format!("the trajectory is {trajectory:?}: each of its numbers must be finite"));
    }
    Ok(())
}

/// Where `trajectory` is, and which way it faces, at rest: what a follower holds when its
/// trajectories stop coming with no goodbye.
pub(crate) fn at_rest(trajectory: &Trajectory) -> Trajectory {
    Trajectory { time: trajectory.time, position: trajectory.position, yaw: trajectory.yaw, ..Trajectory::default() }
}

/// `trajectory` as the thrust must fly it against the rotors' drag, for rotors that drag
/// `induced_drag` seconds a metre under `gravity`: its acceleration, jerk and snap with
/// c·v_level, c·a_level and c·j_level more, c = `induced_drag`·`gravity`.
///
/// The multirotor's rotors hold the body back by their thrust T, times `induced_drag`, times its
/// velocity across their discs, v − (b·v)b with b its down axis. Near hover T is the weight and b
/// is down, and that is the mass times c·v_level: so the thrust is to make that much more
/// acceleration, along the level velocity, and its changes with it. What this leaves out: the
/// body's own drag, ½ρC_dA|v|v; the rotors' drag growing with the thrust, as T/(mg); and the
/// tilt, under which c·v_level has a part along the thrust that the rotors' drag has not, and a
/// climb a part across the discs that it has. The velocity is the trajectory's, not the body's:
/// this is fed forward, and the loops make up the rest.
pub(crate) fn against_drag(trajectory: &Trajectory, induced_drag: f64, gravity: f64) -> Trajectory {
    // With none, the trajectory as it is, to the last digit: adding a 0 can still turn a −0 into
    // a 0.
    if induced_drag == 0.0 {
        return *trajectory;
    }
    let level = |v: [f64; 3]| induced_drag * gravity * DVec3::new(v[0], v[1], 0.0);
    let plus = |derivative: [f64; 3], before: [f64; 3]| (DVec3::from_array(derivative) + level(before)).to_array();
    Trajectory {
        acceleration: plus(trajectory.acceleration, trajectory.velocity),
        jerk: plus(trajectory.jerk, trajectory.acceleration),
        snap: plus(trajectory.snap, trajectory.jerk),
        ..*trajectory
    }
}
