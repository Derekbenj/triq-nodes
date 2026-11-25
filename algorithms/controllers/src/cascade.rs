//! ROScopter's cascade of PID loops for a multirotor, as flightstack corrected it: what a command
//! holds is passed down through position, velocity, acceleration, attitude and body rates, each
//! a loop or a conversion, to a thrust and a torque.
//!
//! ```text
//! position ─▶ velocity ─▶ acceleration ─▶ roll, pitch ─▶ torque about the front and the right
//!                                     └─▶ thrust
//! yaw ─▶ yaw rate ─────────────────────────────────────▶ torque about down
//! ```
//!
//! A mode enters the chain where its values are, and a throttle becomes a thrust on the way.
//! Inside, the attitude is roll, pitch and yaw, as ROScopter has it, so the modes with angles
//! cannot work at ±90° of pitch, where roll and yaw are not defined: they are refused there.
mod node;

pub use node::{CascadeNode, CascadePorts};

use crate::pid::shown;
use crate::{Follows, Pid, PidGains};
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use triq_message_types::{ControlCommand, Motion, Wrench, modes};

/// A cascade's settings: the vehicle, each loop, and the limits on what it asks for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CascadeSettings {
    /// Kilograms.
    pub mass: f64,
    /// Metres per second squared.
    pub gravity: f64,
    /// From north, east and down position to the velocity to fly at: m/s per m.
    pub position: [PidGains; 3],
    /// From north, east and down velocity to the acceleration to fly with: g per m/s.
    pub velocity: [PidGains; 3],
    /// From roll, pitch and yaw to the torque about the body's front, right and down: N m per
    /// rad. Yaw is held this way in the mode with an attitude and a thrust.
    pub attitude: [PidGains; 3],
    /// From the roll, pitch and yaw rate to torque: N m per rad/s.
    pub rates: [PidGains; 3],
    /// From yaw to the yaw rate to turn at: rad/s per rad. Yaw is held this way in the modes
    /// with a position, and with an attitude and a throttle.
    pub yaw: PidGains,
    /// Radians: the most roll and pitch asked for.
    pub max_angle: [f64; 2],
    /// Radians per second: the most roll, pitch and yaw rate asked for.
    pub max_rate: [f64; 3],
    /// Newton metres: the most torque about the body's front, right and down. Asked for more
    /// about down than its rotors' reaction makes at the thrust they have, a multirotor's
    /// allocation raises their thrust to make it.
    pub max_torque: [f64; 3],
    /// The least and the most throttle. Every mode's thrust is kept between what these make.
    pub min_throttle: f64,
    pub max_throttle: f64,
    /// The throttle that hovers: a throttle is a thrust of the weight times throttle over this.
    pub equilibrium_throttle: f64,
    /// Seconds a command is followed for, in the time of the motions it answers, unless a newer
    /// one comes. 0 follows it until a newer one comes.
    pub timeout: f64,
}

impl Default for CascadeSettings {
    /// ROScopter's gains and limits as flightstack has them, for its 3.5 kg quadcopter, but for
    /// the torque about down. The reference quad's rotors make at most κ·T about down without
    /// raising their thrust T, with κ = k_Q/k_T = 0.0187 m: at the least thrust this sends, 0.4
    /// over the 0.65 that hovers of the weight, 21.1 N, 0.395 N m. So 0.39 N m, and the two loops
    /// that make torque about down are held to it, as the quaternion controller's is: no torque
    /// about down raises the rotors' thrust at any thrust this sends. The reference has 10.
    fn default() -> Self {
        let pid = |kp, ki, kd, min, max| PidGains { kp, ki, kd, tau: 0.05, min, max };
        let free = None;
        Self {
            mass: 3.5,
            gravity: 9.81,
            position: [
                pid(0.5, 0.01, 0.1, free, free),
                pid(1.0, 0.01, 0.4, free, free),
                pid(1.0, 0.0, 0.4, free, free),
            ],
            // Down: up to 1/0.65 g upward and 0.5 g downward.
            velocity: [
                pid(0.1, 0.01, 0.1, free, free),
                pid(0.1, 0.01, 0.1, free, free),
                pid(0.4, 0.01, 0.1, Some(-1.0 / 0.65), Some(0.5)),
            ],
            attitude: [
                pid(5.0, 0.0, 0.8, Some(-10.0), Some(10.0)),
                pid(5.0, 0.0, 0.8, Some(-10.0), Some(10.0)),
                pid(2.0, 0.002, 1.0, Some(-0.39), Some(0.39)),
            ],
            rates: [
                pid(0.5, 0.0, 0.0, Some(-10.0), Some(10.0)),
                pid(0.5, 0.0, 0.0, Some(-10.0), Some(10.0)),
                pid(0.5, 0.0, 0.0, Some(-0.39), Some(0.39)),
            ],
            yaw: pid(4.0, 0.0, 2.0, Some(-1.0), Some(1.0)),
            max_angle: [25f64.to_radians(); 2],
            max_rate: [60f64.to_radians(); 3],
            max_torque: [10.0, 10.0, 0.39],
            min_throttle: 0.4,
            max_throttle: 0.85,
            equilibrium_throttle: 0.65,
            timeout: 0.5,
        }
    }
}

impl CascadeSettings {
    /// Why these settings make no controller, if they do not.
    pub fn check(&self) -> Result<(), String> {
        let positive = |value: f64| value.is_finite() && value > 0.0;
        let (mass, gravity) = (self.mass, self.gravity);
        if !positive(mass) || !positive(gravity) || !(mass * gravity).is_finite() {
            return Err(format!("mass is {mass} kg and gravity {gravity} m/s²: each must be more than 0"));
        }
        let named = [
            ("position", &self.position),
            ("velocity", &self.velocity),
            ("attitude", &self.attitude),
            ("rates", &self.rates),
        ];
        for (name, gains) in named {
            for (axis, gains) in gains.iter().enumerate() {
                gains.check().map_err(|problem| format!("{name}[{axis}]: {problem}"))?;
            }
        }
        self.yaw.check().map_err(|problem| format!("yaw: {problem}"))?;
        if !self.max_angle.iter().all(|angle| positive(*angle) && *angle < FRAC_PI_2) {
            return Err(format!("max_angle is {:?} rad: each must be more than 0 and less than π/2", self.max_angle));
        }
        if !self.max_rate.iter().chain(&self.max_torque).all(|limit| positive(*limit)) {
            let (rate, torque) = (self.max_rate, self.max_torque);
            return Err(format!("max_rate is {rate:?} and max_torque {torque:?}: each must be more than 0"));
        }
        let (least, hover, most) = (self.min_throttle, self.equilibrium_throttle, self.max_throttle);
        if !(0.0 <= least && least <= hover && hover <= most && most <= 1.0 && hover > 0.0) {
            return Err(format!(
                "min_throttle, equilibrium_throttle and max_throttle are {least}, {hover} and {most}: \
                 they must run from 0 to 1 in that order, and the one that hovers must be more than 0"
            ));
        }
        if !(self.timeout.is_finite() && self.timeout >= 0.0) {
            return Err(format!("timeout is {} s: it must be 0 or more", self.timeout));
        }
        self.held().map(|_| ())
    }

    /// The velocity, attitude and rate loops, each held to what comes after it can make.
    ///
    /// Nothing is added to what these loops ask for before it is limited: the velocity loops'
    /// acceleration by the tilt and thrust it takes, the others' torque by `max_torque`. So that
    /// limit is the loop's own, and the loop knows when it is there and does not learn past it.
    /// The tilt is that of a level acceleration, ±tan of the smaller `max_angle` in g either way
    /// across, and the thrust that of a level body, from 1 − `max_throttle`/`equilibrium_throttle`
    /// to 1 − `min_throttle`/`equilibrium_throttle` g down.
    fn held(&self) -> Result<[[PidGains; 3]; 3], String> {
        let tilt = self.max_angle[0].min(self.max_angle[1]).tan();
        let level = |throttle: f64| 1.0 - throttle / self.equilibrium_throttle;
        let thrust = (level(self.max_throttle), level(self.min_throttle));
        let velocity = [
            hold("velocity[0]", self.velocity[0], (-tilt, tilt), "g that the tilt allows")?,
            hold("velocity[1]", self.velocity[1], (-tilt, tilt), "g that the tilt allows")?,
            hold("velocity[2]", self.velocity[2], thrust, "g that the throttle limits make level")?,
        ];
        let torque = |name: &str, gains: &[PidGains; 3]| -> Result<[PidGains; 3], String> {
            let [front, right, down] = [0, 1, 2].map(|axis| {
                let limit = self.max_torque[axis];
                hold(&format!("{name}[{axis}]"), gains[axis], (-limit, limit), "N m of max_torque")
            });
            Ok([front?, right?, down?])
        };
        Ok([velocity, torque("attitude", &self.attitude)?, torque("rates", &self.rates)?])
    }
}

/// `gains`, held within `least..=most`; refused by `name` if its own limits leave nothing of them.
pub(crate) fn hold(name: &str, gains: PidGains, (least, most): (f64, f64), what: &str) -> Result<PidGains, String> {
    let min = gains.min.map_or(least, |min| min.max(least));
    let max = gains.max.map_or(most, |max| max.min(most));
    if min > max {
        let (typed_min, typed_max) = (shown(gains.min), shown(gains.max));
        let [least, most] = [least, most].map(|limit| (limit * 1000.0).round() / 1000.0);
        return Err(format!(
            "{name}: its min of {typed_min} and max of {typed_max} leave nothing of the {least} to {most} {what}"
        ));
    }
    Ok(PidGains { min: Some(min), max: Some(max), ..gains })
}

/// The loops of one vehicle, and the arithmetic between them.
#[derive(Debug, Clone, PartialEq)]
pub struct Cascade {
    settings: CascadeSettings,
    position: [Pid; 3],
    velocity: [Pid; 3],
    attitude: [Pid; 3],
    rates: [Pid; 3],
    yaw: Pid,
    /// The mode of the last step. When it changes, every loop starts its history again: one
    /// that sat out the last mode would differentiate across all the time it sat out. A loop the
    /// new mode uses keeps what it learned; one it does not use forgets it.
    mode: Option<u32>,
}

impl Cascade {
    pub fn new(settings: CascadeSettings) -> Result<Self, String> {
        settings.check()?;
        let three = |gains: [PidGains; 3]| -> Result<[Pid; 3], String> {
            Ok([Pid::new(gains[0])?, Pid::new(gains[1])?, Pid::new(gains[2])?])
        };
        let [velocity, attitude, rates] = settings.held()?;
        Ok(Self {
            position: three(settings.position)?,
            velocity: three(velocity)?,
            attitude: three(attitude)?,
            rates: three(rates)?,
            yaw: Pid::new(settings.yaw)?,
            mode: None,
            settings,
        })
    }

    /// Clear every loop: what each learned, and its history.
    pub fn reset(&mut self) {
        self.every_loop().for_each(Pid::reset);
        self.mode = None;
    }

    /// The wrench that holds `command`, for a vehicle that moves as `motion` does, `dt` seconds
    /// after the last step. It has the motion's time.
    ///
    /// A step that cannot be taken is refused with the reason, and changes nothing: a command
    /// that is not valid or has no mode, a number that is not finite, or an attitude the mode
    /// cannot work with.
    pub fn step(&mut self, motion: &Motion, command: &ControlCommand, dt: f64) -> Result<Wrench, String> {
        if !command.valid {
            return Err("the command is not valid: there is nothing to hold".into());
        }
        if !command.values.iter().all(|value| value.is_finite()) {
            return Err(format!("the command holds {:?}: each must be a number", command.values));
        }
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("dt is {dt} s: it must be more than 0"));
        }
        let vehicle = Vehicle::new(motion)?;
        let mut next = self.clone();
        if next.mode != Some(command.mode) {
            next.every_loop().for_each(Pid::restart);
            next.mode = Some(command.mode);
        }
        let (torque, thrust) = next.follow(command.mode, command.values, &vehicle, dt)?;
        // A loop with no history now is one this mode does not use: it starts again, and remembers
        // nothing of an earlier use.
        next.every_loop().filter(|loop_| !loop_.has_history()).for_each(Pid::reset);
        *self = next;
        let thrust = thrust.clamp(self.thrust(self.settings.min_throttle), self.thrust(self.settings.max_throttle));
        let limit = DVec3::from_array(self.settings.max_torque);
        Ok(Wrench { time: motion.time, force: [0.0, 0.0, -thrust], torque: torque.clamp(-limit, limit).to_array() })
    }

    fn every_loop(&mut self) -> impl Iterator<Item = &mut Pid> {
        let Self { position, velocity, attitude, rates, yaw, .. } = self;
        position.iter_mut().chain(velocity).chain(attitude).chain(rates).chain([yaw])
    }

    /// The torque and the thrust that hold the four `values` of `mode`.
    fn follow(&mut self, mode: u32, values: [f64; 4], vehicle: &Vehicle, dt: f64) -> Result<(DVec3, f64), String> {
        let [a, b, c, d] = values;
        let position = vehicle.position;
        match mode {
            modes::POSITION_YAW => {
                let north = self.position[0].step(a, position.x, None, dt)?;
                let east = self.position[1].step(b, position.y, None, dt)?;
                let down = self.position[2].step(c, position.z, None, dt)?;
                let yaw_rate = self.turn_to(d, vehicle, dt)?;
                self.hold_velocity(DVec3::new(north, east, down), yaw_rate, vehicle, dt)
            }
            modes::VELOCITY_ALTITUDE_YAW_RATE => {
                let down = self.position[2].step(c, position.z, None, dt)?;
                self.hold_velocity(DVec3::new(a, b, down), d, vehicle, dt)
            }
            modes::ACCELERATION_YAW_RATE => self.make_acceleration(DVec3::new(a, b, c), d, vehicle, dt),
            modes::VELOCITY_YAW_RATE => self.hold_velocity(DVec3::new(a, b, c), d, vehicle, dt),
            modes::POSITION_VERTICAL_VELOCITY_YAW => {
                let north = self.position[0].step(a, position.x, None, dt)?;
                let east = self.position[1].step(b, position.y, None, dt)?;
                let yaw_rate = self.turn_to(d, vehicle, dt)?;
                self.hold_velocity(DVec3::new(north, east, c), yaw_rate, vehicle, dt)
            }
            modes::ATTITUDE_YAW_THROTTLE => {
                let yaw_rate = self.turn_to(c, vehicle, dt)?;
                self.hold_attitude(a, b, yaw_rate, self.thrust(d), vehicle, dt)
            }
            modes::ATTITUDE_YAW_RATE_THROTTLE => self.hold_attitude(a, b, c, self.thrust(d), vehicle, dt),
            modes::BODY_RATES_THROTTLE => self.hold_rates(DVec3::new(a, b, c), self.thrust(d), vehicle, dt),
            modes::WRENCH => Ok((DVec3::new(a, b, c), d)),
            modes::ATTITUDE_YAW_THRUST => {
                let [roll_torque, pitch_torque] = self.hold_tilt(a, b, vehicle, dt)?;
                let yaw_torque = self.hold_yaw(c, vehicle, dt)?;
                Ok((DVec3::new(roll_torque, pitch_torque, yaw_torque), d))
            }
            modes::ATTITUDE_YAW_RATE_THRUST => self.hold_attitude(a, b, c, d, vehicle, dt),
            modes::BODY_RATES_THRUST => self.hold_rates(DVec3::new(a, b, c), d, vehicle, dt),
            mode => Err(format!("the command's mode is {mode}, which is no mode")),
        }
    }

    /// The yaw rate that turns the short way to `yaw`. The loop damps how fast yaw changes, as
    /// measured: a difference of two headings would jump by 2π where they cross ±π.
    fn turn_to(&mut self, yaw: f64, vehicle: &Vehicle, dt: f64) -> Result<f64, String> {
        let euler = vehicle.euler()?;
        self.yaw.step(nearest(yaw, euler.yaw), euler.yaw, Some(euler.rates.z), dt)
    }

    /// The torque that turns the short way to `yaw`, damping how fast yaw changes, as measured.
    fn hold_yaw(&mut self, yaw: f64, vehicle: &Vehicle, dt: f64) -> Result<f64, String> {
        let euler = vehicle.euler()?;
        self.attitude[2].step(nearest(yaw, euler.yaw), euler.yaw, Some(euler.rates.z), dt)
    }

    /// From a north, east and down velocity to the acceleration to fly with.
    fn hold_velocity(
        &mut self,
        target: DVec3,
        yaw_rate: f64,
        vehicle: &Vehicle,
        dt: f64,
    ) -> Result<(DVec3, f64), String> {
        let mut acceleration = DVec3::ZERO;
        for (axis, loop_) in self.velocity.iter_mut().enumerate() {
            acceleration[axis] = loop_.step(target[axis], vehicle.velocity[axis], None, dt)?;
        }
        // Turned from north and east to the body's front and right, level.
        let heading = DQuat::from_rotation_z(vehicle.euler()?.yaw);
        self.make_acceleration(heading.inverse() * acceleration, yaw_rate, vehicle, dt)
    }

    /// From an acceleration in g, along the level front and right and down, to the tilt and the
    /// thrust that make it.
    ///
    /// Per unit of weight, gravity less the thrust along the body's down axis is the
    /// acceleration: a = down − T·b, so T·b = down − a. Pitch and then roll turn b, the body's
    /// down axis, to (sin pitch cos roll, −sin roll, cos pitch cos roll), and so
    /// tan pitch = −a_front / (1 − a_down) and sin roll = a_right / |down − a|.
    fn make_acceleration(
        &mut self,
        acceleration: DVec3,
        yaw_rate: f64,
        vehicle: &Vehicle,
        dt: f64,
    ) -> Result<(DVec3, f64), String> {
        let along = DVec3::Z - acceleration;
        // Near free fall the thrust has no direction worth turning to. Below it, no thrust pulls
        // the body down: it stays upright, and its thrust is the least there is.
        let (roll, pitch) = if along.length() > 0.001 {
            (acceleration.y.atan2(along.x.hypot(along.z)), along.x.atan2(along.z.abs()))
        } else {
            (0.0, 0.0)
        };
        // The thrust that makes the downward acceleration at the tilt the body has now: |down − a|
        // weights once the body has the tilt asked for. On its side, no thrust makes it.
        if vehicle.upright.abs() < 1e-6 {
            return Err("the body is on its side: no thrust holds it up or lets it down".into());
        }
        let thrust = self.settings.mass * self.settings.gravity * along.z / vehicle.upright;
        self.hold_attitude(roll, pitch, yaw_rate, thrust, vehicle, dt)
    }

    /// The torque that holds a roll, a pitch and a yaw rate.
    fn hold_attitude(
        &mut self,
        roll: f64,
        pitch: f64,
        yaw_rate: f64,
        thrust: f64,
        vehicle: &Vehicle,
        dt: f64,
    ) -> Result<(DVec3, f64), String> {
        let [roll_torque, pitch_torque] = self.hold_tilt(roll, pitch, vehicle, dt)?;
        let most = self.settings.max_rate[2];
        let yaw_torque = self.rates[2].step(yaw_rate.clamp(-most, most), vehicle.rates.z, None, dt)?;
        Ok((DVec3::new(roll_torque, pitch_torque, yaw_torque), thrust))
    }

    /// The torque about the front and the right that holds a roll and a pitch. The loops damp
    /// how fast roll and pitch change, which the body's rates are only when it is level.
    fn hold_tilt(&mut self, roll: f64, pitch: f64, vehicle: &Vehicle, dt: f64) -> Result<[f64; 2], String> {
        let euler = vehicle.euler()?;
        let [most_roll, most_pitch] = self.settings.max_angle;
        let roll_torque =
            self.attitude[0].step(roll.clamp(-most_roll, most_roll), euler.roll, Some(euler.rates.x), dt)?;
        let pitch_torque =
            self.attitude[1].step(pitch.clamp(-most_pitch, most_pitch), euler.pitch, Some(euler.rates.y), dt)?;
        Ok([roll_torque, pitch_torque])
    }

    /// The torque that holds the body's roll, pitch and yaw rates.
    fn hold_rates(&mut self, target: DVec3, thrust: f64, vehicle: &Vehicle, dt: f64) -> Result<(DVec3, f64), String> {
        let mut torque = DVec3::ZERO;
        for (axis, loop_) in self.rates.iter_mut().enumerate() {
            let most = self.settings.max_rate[axis];
            torque[axis] = loop_.step(target[axis].clamp(-most, most), vehicle.rates[axis], None, dt)?;
        }
        Ok((torque, thrust))
    }

    /// Newtons of a throttle: the weight times throttle over the throttle that hovers.
    fn thrust(&self, throttle: f64) -> f64 {
        self.settings.mass * self.settings.gravity * (throttle / self.settings.equilibrium_throttle)
    }
}

/// Told there is nothing to hold, it lets go and sends nothing. When its commands stop coming with
/// no goodbye, it holds the vehicle still: a velocity of nothing and no yaw rate,
/// `VELOCITY_YAW_RATE` with nothing. It trusts the estimate's velocity, and holds no place: what
/// pushes the vehicle moves it.
impl Follows for Cascade {
    type Told = ControlCommand;
    type Answer = Wrench;
    const HOLDS: &'static str = "the vehicle still, at a velocity of nothing and no yaw rate";

    fn start_again(&mut self) {
        self.reset();
    }

    fn sees_it_is_over(&self) -> bool {
        true
    }

    fn follow(&mut self, motion: &Motion, command: &ControlCommand, dt: f64) -> Result<Wrench, String> {
        self.step(motion, command, dt)
    }

    fn hold(&self, motion: &Motion, _last: &ControlCommand) -> ControlCommand {
        ControlCommand { time: motion.time, mode: modes::VELOCITY_YAW_RATE, values: [0.0; 4], valid: true }
    }

    fn farewell(_time: f64) -> Option<Wrench> {
        None
    }
}

/// `angle`, a whole number of turns away, so that it is within half a turn of `from`.
pub(crate) fn nearest(angle: f64, from: f64) -> f64 {
    from + (angle - from + PI).rem_euclid(TAU) - PI
}

/// What the cascade needs of a motion.
struct Vehicle {
    position: DVec3,
    velocity: DVec3,
    /// About the body's front, right and down.
    rates: DVec3,
    /// How much of the body's down axis points down: cos(roll)·cos(pitch).
    upright: f64,
    /// None at ±90° of pitch.
    euler: Option<Euler>,
}

/// Roll, pitch and yaw, and how fast each changes.
struct Euler {
    roll: f64,
    pitch: f64,
    yaw: f64,
    rates: DVec3,
}

impl Vehicle {
    fn new(motion: &Motion) -> Result<Self, String> {
        let Motion { time, position, velocity, attitude, rates, .. } = *motion;
        let mut numbers = [time].into_iter().chain(position).chain(velocity).chain(attitude).chain(rates);
        if !numbers.all(f64::is_finite) {
            return Err(format!("the motion is {motion:?}: each of its numbers must be finite"));
        }
        let attitude = DQuat::from_array(attitude);
        if !(attitude.length() > 0.0 && attitude.length().is_finite()) {
            return Err(format!("the attitude is {attitude}, which is no rotation"));
        }
        // The body's front, right and down axes, in the world's.
        let DMat3 { x_axis: front, y_axis: right, z_axis: down } = DMat3::from_quat(attitude.normalize());
        let rates = DVec3::from_array(rates);
        let level = front.x.hypot(front.y);
        let euler = (level >= 1e-6).then(|| {
            let (roll, pitch, yaw) = (right.z.atan2(down.z), (-front.z).atan2(level), front.y.atan2(front.x));
            // How fast the angles change, from the body's rates.
            let (sin_roll, cos_roll) = roll.sin_cos();
            let turning = rates.y * sin_roll + rates.z * cos_roll;
            let changing = DVec3::new(
                rates.x + turning * pitch.tan(),
                rates.y * cos_roll - rates.z * sin_roll,
                turning / pitch.cos(),
            );
            Euler { roll, pitch, yaw, rates: changing }
        });
        Ok(Self {
            position: DVec3::from_array(position),
            velocity: DVec3::from_array(velocity),
            rates,
            upright: down.z,
            euler,
        })
    }

    fn euler(&self) -> Result<&Euler, String> {
        self.euler.as_ref().ok_or_else(|| "the body is pitched ±90°, where roll and yaw are not defined".into())
    }
}
