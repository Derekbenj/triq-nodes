//! An inertial measurement unit: an accelerometer and a gyroscope on three axes, the mount's.
mod node;

pub use node::{ImuNode, ImuPorts};

use crate::noise::{Process, RandomWalk, Stream, WhiteNoise, constant_bias};
use crate::riding::{Clock, check_riding, not_negative, ride};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use triq_message_types as wire;

/// An IMU's settings: the mount it rides, how often it reads, and its errors.
///
/// The accelerometer's errors are in m/s², and the gyroscope's in rad/s, on each of the mount's
/// axes. Each instrument has a constant bias, drawn once from its range, a bias that walks, and
/// white noise.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ImuSettings {
    /// Which of the body's mounts it rides.
    pub mount: u32,
    /// Readings a second of the mounts' time.
    pub hz: f64,
    /// What decides its errors: the same seed makes the same errors.
    pub seed: u64,
    /// The range its constant bias is drawn from, uniformly from minus this to this.
    pub accelerometer_bias: f64,
    /// The density of its walking bias, per √s.
    pub accelerometer_walk: f64,
    /// The density of its white noise, per √Hz.
    pub accelerometer_noise: f64,
    /// The same three, of the gyroscope.
    pub gyroscope_bias: f64,
    pub gyroscope_walk: f64,
    pub gyroscope_noise: f64,
}

impl Default for ImuSettings {
    /// ROSflight's standalone simulator's IMU, at its 400 Hz: white noise of σ 0.2 m/s² and
    /// 0.0226 rad/s a reading, bias walks of 1e-5 m/s² and rad/s a reading, bias ranges of
    /// 0.6 m/s² and 0.25 rad/s. The README shows the conversion.
    fn default() -> Self {
        Self {
            mount: 0,
            hz: 400.0,
            seed: 0,
            accelerometer_bias: 0.6,
            accelerometer_walk: 2e-4,
            accelerometer_noise: 0.01,
            gyroscope_bias: 0.25,
            gyroscope_walk: 2e-4,
            gyroscope_noise: 0.00113,
        }
    }
}

impl ImuSettings {
    /// Why these settings make no IMU, if they do not.
    pub fn check(&self) -> Result<(), String> {
        check_riding(self.mount, self.hz)?;
        let errors = [
            ("accelerometer_bias", self.accelerometer_bias),
            ("accelerometer_walk", self.accelerometer_walk),
            ("accelerometer_noise", self.accelerometer_noise),
            ("gyroscope_bias", self.gyroscope_bias),
            ("gyroscope_walk", self.gyroscope_walk),
            ("gyroscope_noise", self.gyroscope_noise),
        ];
        errors.into_iter().try_for_each(|(name, value)| not_negative(name, value))
    }
}

/// An IMU riding a mount: it reads the mount's specific force and rates, each with its errors.
#[derive(Debug, Clone)]
pub struct Imu {
    settings: ImuSettings,
    clock: Clock,
    accelerometer: Errors,
    gyroscope: Errors,
}

impl Imu {
    pub fn new(settings: ImuSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self::start(settings))
    }

    /// An IMU that has read nothing yet, with its errors as they are when it starts.
    fn start(settings: ImuSettings) -> Self {
        let ImuSettings { hz, seed, .. } = settings;
        let accelerometer = Errors {
            bias: constant_bias(settings.accelerometer_bias, Stream::new(seed, Process::AccelerometerBias)),
            walk: RandomWalk::new(settings.accelerometer_walk, Stream::new(seed, Process::AccelerometerWalk)),
            noise: WhiteNoise::new(settings.accelerometer_noise, hz, Stream::new(seed, Process::AccelerometerNoise)),
        };
        let gyroscope = Errors {
            bias: constant_bias(settings.gyroscope_bias, Stream::new(seed, Process::GyroscopeBias)),
            walk: RandomWalk::new(settings.gyroscope_walk, Stream::new(seed, Process::GyroscopeWalk)),
            noise: WhiteNoise::new(settings.gyroscope_noise, hz, Stream::new(seed, Process::GyroscopeNoise)),
        };
        Self { settings, clock: Clock::new(hz), accelerometer, gyroscope }
    }

    /// What it reads of a body's `mounts`, if a reading is due, with their time.
    ///
    /// Mounts from before those heard last are from a world that started again, and start the
    /// IMU again, as a new IMU of the same settings. A body without its mount, or a mount whose
    /// numbers are not all finite, is refused, and changes nothing.
    pub fn read(&mut self, mounts: &wire::Mounts) -> Result<Option<wire::Imu>, String> {
        let mount = ride(mounts, self.settings.mount)?;
        if self.clock.went_back(mount.time) {
            *self = Self::start(self.settings);
        }
        let Some(dt) = self.clock.tick(mount.time) else { return Ok(None) };
        let acceleration = DVec3::from_array(mount.specific_force) + self.accelerometer.step(dt);
        let angular_rate = DVec3::from_array(mount.rates) + self.gyroscope.step(dt);
        Ok(Some(wire::Imu {
            time: mount.time,
            acceleration: acceleration.to_array(),
            angular_rate: angular_rate.to_array(),
        }))
    }
}

/// The errors of one instrument of three axes.
#[derive(Debug, Clone)]
struct Errors {
    bias: [f64; 3],
    walk: RandomWalk<3>,
    noise: WhiteNoise<3>,
}

impl Errors {
    /// Its error in a reading `dt` seconds after its last.
    fn step(&mut self, dt: f64) -> DVec3 {
        DVec3::from_array(self.bias) + DVec3::from_array(self.walk.step(dt)) + DVec3::from_array(self.noise.sample())
    }
}
