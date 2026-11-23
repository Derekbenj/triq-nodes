//! What both followers share: the loops from where a trajectory is to the acceleration to make,
//! and what they need of a motion and a trajectory.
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
