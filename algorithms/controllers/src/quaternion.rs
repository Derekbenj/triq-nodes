//! A multirotor's attitude held with no Euler angles in it: nothing between the attitude it is
//! given and the torque it sends is a roll, a pitch or a yaw, so no attitude, of the body or of
//! its target, is singular. It is the second track's controller, after the flatness follower.
//!
//! The error comes of p = q⁻¹ ⊗ q_t, the turn from the body to the target in the body's axes, split
//! into a tilt and a turn about down, the tilt first. d = p·ẑ is the target's down axis in the
//! body's axes. The shortest arc from ẑ to d is about ẑ × d = (−d_y, d_x, 0) by the angle α between
//! them, cos α = d_z, and so it is p_tilt = (−d_y, d_x, 0, 1 + d_z) made unit length, whose
//! w = cos(α/2) is never less than 0. What is left, p_yaw = p_tilt⁻¹ ⊗ p, takes ẑ to p_tilt⁻¹·d = ẑ:
//! a turn about down alone. The error is −2·(p_tilt.x, p_tilt.y, sign(p_yaw.w)·p_yaw.z): 2 sin(α/2)
//! of tilt and 2 sin(β/2) about down, each the short way round. To first order it is −2 times p's
//! vector part, the whole turn. Only the turn about down changes sign, at a half turn of heading;
//! taken whole, the quaternion's w changes sign there too, and turns the tilt over with it. At a
//! tilt of exactly a half turn every level axis is as short, and the tilt is taken about the
//! body's own front. Lee's ½(R_tᵀR − RᵀR_t)∨ is sin φ about the axis of a turn φ, which is the
//! same to first order, and nothing at a half turn.
//!
//! What the body needs anyway is fed forward: ω × Jω to keep turning as it does, and J times how
//! fast the reference's rates change in the body's axes. With R and R_d the body's and the
//! reference's attitudes, those rates are ω_r = RᵀR_d ω_d, and as Ṙ = R[ω]× and
//! Ṙ_d ω_d = R_d(ω_d × ω_d) = 0, ω̇_r = RᵀR_d α_d − ω × ω_r. So on the reference, the body turns
//! exactly as it does. That is held to the torque limit, and per axis a PID turns the error into
//! the rest, damped by the rate error ω − ω_r, within the room the limit leaves it.
mod node;

pub use node::{QuaternionNode, QuaternionPorts};

use crate::cascade::hold;
use crate::{Follows, Pid, PidGains};
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;
use triq_message_types::{AttitudeCommand, AttitudeReference, Motion, Wrench};

/// A quaternion controller's settings: the vehicle, its loops, and the limits on what it asks for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct QuaternionSettings {
    /// Kilograms, and metres per second squared: the weight it carries while it holds the vehicle
    /// level, when its commands stop coming with no goodbye.
    pub mass: f64,
    pub gravity: f64,
    /// About the centre of mass along the body's axes, in kilogram square metres, row by row.
    pub inertia: [[f64; 3]; 3],
    /// From the error about the body's front, right and down to torque: N m per unit of error,
    /// a radian of a small one, damped by the rate error in N m per rad/s.
    pub attitude: [PidGains; 3],
    /// Newton metres: the most torque about the body's front, right and down. Asked for more
    /// about down than its rotors' reaction makes at the thrust they have, a multirotor's
    /// allocation raises their thrust to make it.
    pub max_torque: [f64; 3],
    /// Newtons: the least and the most thrust.
    pub min_thrust: f64,
    pub max_thrust: f64,
    /// Radians: the most a target's down axis may be from the world's, from more than 0 to less
    /// than π/2. None is no limit, for a vehicle meant to flip.
    pub max_tilt: Option<f64>,
    /// Per second: how fast a hold stops a rise or a fall, when its commands stop coming with no
    /// goodbye. It asks for the weight and the mass times this times the speed down more: the
    /// rise or fall dies in one over this, in seconds.
    pub vertical_damping: f64,
    /// Seconds a command is followed for, in the time of the motions it answers, unless a newer
    /// one comes. 0 follows it until a newer one comes.
    pub timeout: f64,
}

impl Default for QuaternionSettings {
    /// flightstack's `ControllerConfig` for its 3.5 kg quadcopter, as the cascade has it: its
    /// attitude loops, its torque limit about the front and the right, and the thrust of its
    /// throttle limits, 0.4 to 0.85 where 0.65 hovers. About down, the reference quad's rotors
    /// make at most κ·T without raising their thrust T, with κ = k_Q/k_T = 0.0187 m: at the least
    /// thrust this sends, 21.1 N, 0.395 N m. So 0.39 N m, where the reference has 10, and no torque
    /// about down raises the rotors' thrust at any thrust this sends.
    fn default() -> Self {
        let pid = |kp, ki, kd, most: f64| PidGains { kp, ki, kd, tau: 0.05, min: Some(-most), max: Some(most) };
        let weight = 3.5 * 9.81;
        Self {
            mass: 3.5,
            gravity: 9.81,
            inertia: [[0.08, 0.0, 0.0], [0.0, 0.08, 0.0], [0.0, 0.0, 0.12]],
            attitude: [pid(5.0, 0.0, 0.8, 10.0), pid(5.0, 0.0, 0.8, 10.0), pid(2.0, 0.002, 1.0, 0.39)],
            max_torque: [10.0, 10.0, 0.39],
            min_thrust: weight * 0.4 / 0.65,
            max_thrust: weight * 0.85 / 0.65,
            max_tilt: Some(25f64.to_radians()),
            // A rise or fall dies in a second. From 3 m/s, the fastest the path legs fly by
            // default, that asks for 3 m/s² more or less than the weight's thrust, within both the
            // least thrust, 3.77 m/s² below it, and the most, 3.02 above it.
            vertical_damping: 1.0,
            timeout: 0.5,
        }
    }
}

impl QuaternionSettings {
    /// Why these settings make no controller, if they do not.
    pub fn check(&self) -> Result<(), String> {
        let positive = |value: f64| value.is_finite() && value > 0.0;
        let (mass, gravity) = (self.mass, self.gravity);
        if !positive(mass) || !positive(gravity) || !(mass * gravity).is_finite() {
            return Err(format!("mass is {mass} kg and gravity {gravity} m/s²: each must be more than 0"));
        }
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
        if !(self.vertical_damping.is_finite() && self.vertical_damping > 0.0) {
            return Err(format!("vertical_damping is {} /s: it must be more than 0", self.vertical_damping));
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

    /// The attitude loops, each held within its `max_torque`. Each step it is held within what
    /// is left of it by what is fed forward as well.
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
        let Motion { time, attitude: body, rates, .. } = *motion;
        if !time.is_finite() || !rates.iter().all(|rate| rate.is_finite()) {
            return Err(format!("the motion's time is {time} and its rates {rates:?}: each must be a number"));
        }
        let body = rotation("the body's attitude", body)?;
        let rates = DVec3::from_array(rates);
        let AttitudeReference { attitude: reference, rates: reference_rates, angular_acceleration, .. } =
            command.reference;
        let reference = rotation("the reference's attitude", reference)?;
        if !reference_rates.iter().chain(&angular_acceleration).all(|value| value.is_finite()) {
            return Err(format!(
                "the reference's rates are {reference_rates:?} and its angular acceleration \
                 {angular_acceleration:?}: each must be a number"
            ));
        }
        for (name, thrust) in [("the reference's thrust", command.reference.thrust), ("the thrust", command.thrust)] {
            if !(thrust.is_finite() && thrust >= 0.0) {
                return Err(format!("{name} is {thrust} N: it must be 0 or more"));
            }
        }
        let (target, thrust) = self.within_tilt(rotation("the attitude to aim at", command.attitude)?, command.thrust);

        let error = error(body, target);
        // The reference's rates, and how fast they change, in the body's axes.
        let into_body = body.inverse() * reference;
        let reference_rates = into_body * DVec3::from_array(reference_rates);
        let reference_acceleration = into_body * DVec3::from_array(angular_acceleration) - rates.cross(reference_rates);
        // What turns the body as the reference turns, held to the limit before the loops have the rest.
        let fed_forward = rates.cross(self.inertia * rates) + self.inertia * reference_acceleration;
        if !fed_forward.is_finite() {
            return Err(format!("what turns the body at {rates} rad/s as the reference turns is {fed_forward}"));
        }
        let limit = DVec3::from_array(self.settings.max_torque);
        let fed_forward = fed_forward.clamp(-limit, limit);
        let rate_error = rates - reference_rates;

        let mut next = self.clone();
        let mut torque = fed_forward;
        for (axis, loop_) in next.attitude.iter_mut().enumerate() {
            let room = (-limit[axis] - fed_forward[axis], limit[axis] - fed_forward[axis]);
            torque[axis] += loop_.step_within(0.0, error[axis], Some(rate_error[axis]), dt, room.0, room.1)?;
        }
        // What the force asked for makes along the axis the body has. Pushing the other way it
        // would push the body down, and the least thrust is sent.
        let made = thrust * (target * DVec3::Z).dot(body * DVec3::Z);
        *self = next;
        let thrust = made.max(self.settings.min_thrust).min(self.settings.max_thrust);
        Ok(Wrench { time, force: [0.0, 0.0, -thrust], torque: torque.clamp(-limit, limit).to_array() })
    }

    /// `target`, turned toward level about the level axis square to its tilt until it is within
    /// `max_tilt`; and the thrust that makes there the upward force `thrust` makes at `target`,
    /// or none if that pushes down. What the limit takes away is the force across: the same target
    /// and thrust are aimed at and pushed with. It keeps the way the target tilts, and the turn
    /// about down left once its tilt is taken off the shortest way. That is not the heading a
    /// flatness follower builds a target for, where the target tilts both along that heading
    /// and across it: the flatness follower holds the tilt itself, and this is a backstop for
    /// whoever else sends attitudes.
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

/// Told there is nothing to hold, it lets go and sends nothing. When its commands stop coming with
/// no goodbye, it holds the vehicle level, facing as it does: the body's own attitude with its
/// tilt taken off the shortest way, nothing turning in it, so the error about down is none and
/// the damping of the rate about down alone stops a turn. Its thrust carries the weight and stops
/// a rise or fall, m·(g + k·v_down) with k its `vertical_damping`, within its thrust limits. It
/// has no loop on a velocity across, and does not stop a drift over the ground.
impl Follows for QuaternionController {
    type Told = AttitudeCommand;
    type Answer = Wrench;
    const HOLDS: &'static str = "the vehicle level, turning at no yaw rate, neither rising nor falling";

    fn start_again(&mut self) {
        self.reset();
    }

    fn sees_it_is_over(&self) -> bool {
        true
    }

    fn follow(&mut self, motion: &Motion, command: &AttitudeCommand, dt: f64) -> Result<Wrench, String> {
        self.step(motion, command, dt)
    }

    fn hold(&self, motion: &Motion, _last: &AttitudeCommand) -> AttitudeCommand {
        // An attitude that is no rotation is the step's to refuse.
        let body = rotation("the body's attitude", motion.attitude).unwrap_or(DQuat::IDENTITY);
        let level = (DQuat::from_rotation_arc(body * DVec3::Z, DVec3::Z) * body).to_array();
        let QuaternionSettings { mass, gravity, vertical_damping, min_thrust, max_thrust, .. } = self.settings;
        let thrust = (mass * (gravity + vertical_damping * motion.velocity[2])).clamp(min_thrust, max_thrust);
        // A speed that is not a number is the step's to refuse; the thrust is then the weight's.
        let thrust = if thrust.is_finite() { thrust } else { (mass * gravity).clamp(min_thrust, max_thrust) };
        let reference = AttitudeReference { attitude: level, rates: [0.0; 3], angular_acceleration: [0.0; 3], thrust };
        AttitudeCommand { time: motion.time, reference, attitude: level, thrust, valid: true }
    }

    fn farewell(_time: f64) -> Option<Wrench> {
        None
    }
}

/// The error the loops turn into torque, for a body at `body` aiming at `target`: the tilt from
/// the body's down axis to the target's, and then the turn about down that is left, each the
/// short way round, as the module says.
fn error(body: DQuat, target: DQuat) -> DVec3 {
    let turn = body.inverse() * target;
    let down = turn * DVec3::Z;
    let arc = DQuat::from_xyzw(-down.y, down.x, 0.0, 1.0 + down.z);
    // Its length is 2 cos(α/2): none only for a tilt of a half turn.
    let tilt = if arc.length() > 1e-9 { arc.normalize() } else { DQuat::from_xyzw(1.0, 0.0, 0.0, 0.0) };
    let about_down = tilt.inverse() * turn;
    let short = if about_down.w < 0.0 { -about_down.z } else { about_down.z };
    -2.0 * DVec3::new(tilt.x, tilt.y, short)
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
