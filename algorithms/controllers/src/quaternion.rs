//! A multirotor's attitude held with no Euler angles in it: nothing between the attitude it is
//! given and the torque it sends is a roll, a pitch or a yaw, so no attitude, of the body or of
//! its target, is singular. It is the second track's controller, after the flatness follower.
//!
//! The error is the turn from the target to the body, the quaternion q_e = q_t⁻¹ ⊗ q, whose
//! vector part is along the turn's axis in the body's axes (and the target's: a turn leaves its
//! axis where it is). Twice that, the short way round, 2·sign(w)·(x, y, z), is 2 sin(φ/2) about
//! the axis of a turn φ: φ to first order, and largest at a half turn. Lee's ½(R_tᵀR − RᵀR_t)∨ is
//! sin φ about the same axis, 2·w·(x, y, z): the same to first order, and nothing at a half turn.
//!
//! Per axis, a PID turns the error into torque, damped by the rate error: the body's rates less
//! the reference's, carried into the body's axes. To that is added what the body needs anyway:
//! ω × Jω to keep turning as it does, and J times how fast the reference's rates change in the
//! body's axes. With R and R_d the body's and the reference's attitudes, those rates are
//! ω_r = RᵀR_d ω_d, and as Ṙ = R[ω]× and Ṙ_d ω_d = R_d(ω_d × ω_d) = 0,
//! ω̇_r = RᵀR_d α_d − ω × ω_r. So on the reference, the body turns exactly as it does.
mod node;

pub use node::{QuaternionNode, QuaternionPorts};

use crate::cascade::hold;
use crate::{Pid, PidGains};
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;
use triq_message_types::{AttitudeCommand, AttitudeReference, Motion, Wrench};

/// A quaternion controller's settings: the vehicle, its loops, and the limits on what it asks for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct QuaternionSettings {
    /// About the centre of mass along the body's axes, in kilogram square metres, row by row.
    pub inertia: [[f64; 3]; 3],
    /// From the error about the body's front, right and down to torque: N m per unit of error,
    /// a radian of a small one, damped by the rate error in N m per rad/s.
    pub attitude: [PidGains; 3],
    /// Newton metres: the most torque about the body's front, right and down.
    pub max_torque: [f64; 3],
    /// Newtons: the least and the most thrust.
    pub min_thrust: f64,
    pub max_thrust: f64,
    /// Radians: the most a target's down axis may be from the world's, from more than 0 to less
    /// than π/2. None is no limit, for a vehicle meant to flip.
    pub max_tilt: Option<f64>,
    /// Seconds a command is followed for, in the time of the motions it answers, unless a newer
    /// one comes. 0 follows it until a newer one comes.
    pub timeout: f64,
}

impl Default for QuaternionSettings {
    /// flightstack's `ControllerConfig` for its 3.5 kg quadcopter, as the cascade has it: its
    /// attitude loops, its torque limit, and the thrust of its throttle limits, 0.4 to 0.85
    /// where 0.65 hovers.
    fn default() -> Self {
        let pid = |kp, ki, kd| PidGains { kp, ki, kd, tau: 0.05, min: Some(-10.0), max: Some(10.0) };
        let weight = 3.5 * 9.81;
        Self {
            inertia: [[0.08, 0.0, 0.0], [0.0, 0.08, 0.0], [0.0, 0.0, 0.12]],
            attitude: [pid(5.0, 0.0, 0.8), pid(5.0, 0.0, 0.8), pid(2.0, 0.002, 1.0)],
            max_torque: [10.0; 3],
            min_thrust: weight * 0.4 / 0.65,
            max_thrust: weight * 0.85 / 0.65,
            max_tilt: Some(25f64.to_radians()),
            timeout: 0.5,
        }
    }
}

impl QuaternionSettings {
    /// Why these settings make no controller, if they do not.
    pub fn check(&self) -> Result<(), String> {
        let inertia = self.inertia();
        if !inertia.is_finite() || inertia != inertia.transpose() {
            return Err(format!("inertia is {:?}: it must be finite and symmetric", self.inertia));
        }
        // Sylvester's criterion: a symmetric matrix is positive definite when its leading minors
        // are all positive. Then every turn of the body takes energy.
        let [x, y, _] = inertia.to_cols_array_2d();
        if [x[0], x[0] * y[1] - x[1] * y[0], inertia.determinant()].iter().any(|minor| *minor <= 0.0) {
            return Err(format!("inertia is {:?}: it must be positive definite", self.inertia));
        }
        if !self.max_torque.iter().all(|limit| limit.is_finite() && *limit > 0.0) {
            return Err(format!("max_torque is {:?}: each must be more than 0", self.max_torque));
        }
        let (least, most) = (self.min_thrust, self.max_thrust);
        if !(0.0 <= least && least <= most && most.is_finite()) {
            return Err(format!(
                "min_thrust is {least} N and max_thrust {most} N: they must run from 0 up, in that order"
            ));
        }
        if let Some(tilt) = self.max_tilt
            && !(tilt > 0.0 && tilt < FRAC_PI_2)
        {
            return Err(format!("max_tilt is {tilt} rad: it must be more than 0 and less than π/2, or null"));
        }
        if !(self.timeout.is_finite() && self.timeout >= 0.0) {
            return Err(format!("timeout is {} s: it must be 0 or more", self.timeout));
        }
        self.held().map(|_| ())
    }

    /// The inertia as a matrix: the settings list it row by row.
    fn inertia(&self) -> DMat3 {
        DMat3::from_cols_array_2d(&self.inertia).transpose()
    }

    /// The attitude loops, each held within its `max_torque`. What is fed forward is added to
    /// their torque before it is limited, so the limit is theirs only as far as that is small.
    fn held(&self) -> Result<[PidGains; 3], String> {
        let [front, right, down] = [0, 1, 2].map(|axis| {
            let limit = self.max_torque[axis];
            self.attitude[axis].check().map_err(|problem| format!("attitude[{axis}]: {problem}"))?;
            hold(&format!("attitude[{axis}]"), self.attitude[axis], (-limit, limit), "N m of max_torque")
        });
        Ok([front?, right?, down?])
    }
}

/// The loops of one vehicle, and the arithmetic between them.
#[derive(Debug, Clone, PartialEq)]
pub struct QuaternionController {
    settings: QuaternionSettings,
    inertia: DMat3,
    attitude: [Pid; 3],
}

impl QuaternionController {
    pub fn new(settings: QuaternionSettings) -> Result<Self, String> {
        settings.check()?;
        let [front, right, down] = settings.held()?;
        Ok(Self {
            inertia: settings.inertia(),
            attitude: [Pid::new(front)?, Pid::new(right)?, Pid::new(down)?],
            settings,
        })
    }

    /// Clear every loop: what each learned, and its history.
    pub fn reset(&mut self) {
        self.attitude.iter_mut().for_each(Pid::reset);
    }

    /// The wrench that holds `command`, for a body that moves as `motion` does, `dt` seconds
    /// after the last step. It has the motion's time.
    ///
    /// A step that cannot be taken is refused with the reason, and changes nothing: a command
    /// that is not valid, an attitude that is no rotation, a thrust less than nothing, or a
    /// number that is not finite, given or worked out.
    pub fn step(&mut self, motion: &Motion, command: &AttitudeCommand, dt: f64) -> Result<Wrench, String> {
        if !command.valid {
            return Err("the command is not valid: there is nothing to hold".into());
        }
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("dt is {dt} s: it must be more than 0"));
        }
        let Motion { time, attitude, rates, .. } = *motion;
        if !time.is_finite() || !rates.iter().all(|rate| rate.is_finite()) {
            return Err(format!("the motion's time is {time} and its rates {rates:?}: each must be a number"));
        }
        let body = rotation("the body's attitude", attitude)?;
        let rates = DVec3::from_array(rates);
        let AttitudeReference { attitude, rates: turning, angular_acceleration, thrust: _ } = command.reference;
        let reference = rotation("the reference's attitude", attitude)?;
        if !turning.iter().chain(&angular_acceleration).all(|value| value.is_finite()) {
            return Err(format!(
                "the reference's rates are {turning:?} and its angular acceleration {angular_acceleration:?}: \
                 each must be a number"
            ));
        }
        for (name, thrust) in [("the reference's thrust", command.reference.thrust), ("the thrust", command.thrust)] {
            if !(thrust.is_finite() && thrust >= 0.0) {
                return Err(format!("{name} is {thrust} N: it must be 0 or more"));
            }
        }
        let (target, thrust) = self.within_tilt(rotation("the attitude to aim at", command.attitude)?, command.thrust);

        // The turn from the target to the body, the short way round. At exactly a half turn both
        // ways are as short, and it turns about (x, y, z) as the quaternion has it.
        let turn = target.inverse() * body;
        let error = 2.0 * if turn.w < 0.0 { -turn.xyz() } else { turn.xyz() };
        // The reference's rates and how fast they change, in the body's axes.
        let carry = body.inverse() * reference;
        let carried = carry * DVec3::from_array(turning);
        let changing = carry * DVec3::from_array(angular_acceleration) - rates.cross(carried);
        let rate_error = rates - carried;

        let mut next = self.clone();
        let mut torque = DVec3::ZERO;
        for (axis, loop_) in next.attitude.iter_mut().enumerate() {
            torque[axis] = loop_.step(0.0, error[axis], Some(rate_error[axis]), dt)?;
        }
        torque += rates.cross(self.inertia * rates) + self.inertia * changing;
        if !torque.is_finite() {
            return Err(format!(
                "the torque for an error of {error} at {rates} rad/s is {torque}: it must be a number"
            ));
        }
        // What the force asked for makes along the axis the body has. Pushing the other way, it
        // makes nothing.
        let made = thrust * (target * DVec3::Z).dot(body * DVec3::Z);
        *self = next;
        let limit = DVec3::from_array(self.settings.max_torque);
        let thrust = made.max(self.settings.min_thrust).min(self.settings.max_thrust);
        Ok(Wrench { time, force: [0.0, 0.0, -thrust], torque: torque.clamp(-limit, limit).to_array() })
    }

    /// `target`, turned toward level about the level axis square to its tilt until it is within
    /// `max_tilt`, which keeps its heading and the way it tilts; and the thrust that makes there
    /// the upward force `thrust` makes at `target`, or none if that pushes down. What the limit
    /// takes away is the force across: the same target and thrust are aimed at and pushed with.
    fn within_tilt(&self, target: DQuat, thrust: f64) -> (DQuat, f64) {
        let Some(most) = self.settings.max_tilt else {
            return (target, thrust);
        };
        let down = target * DVec3::Z;
        // Square to the tilt and level, as long as sin(tilt).
        let across = down.cross(DVec3::Z);
        let tilt = across.length().atan2(down.z);
        if tilt <= most {
            return (target, thrust);
        }
        // Upside down, every level axis is square to it: it turns back about its own front.
        let axis = across.try_normalize().unwrap_or(target * DVec3::X);
        let turned = DQuat::from_axis_angle(axis, tilt - most) * target;
        (turned, (thrust * down.z).max(0.0) / most.cos())
    }
}

/// The rotation `attitude` stands for, an x, y, z, w quaternion of any length but none.
pub(crate) fn rotation(name: &str, attitude: [f64; 4]) -> Result<DQuat, String> {
    let quaternion = DQuat::from_array(attitude);
    let length = quaternion.length();
    if !(length > 0.0 && length.is_finite()) {
        return Err(format!("{name} is {attitude:?}, which is no rotation"));
    }
    Ok(quaternion / length)
}
