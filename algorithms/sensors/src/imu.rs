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
    /// The accelerometer's constant bias is drawn from minus this to this, m/s².
    pub accelerometer_bias_range: f64,
    /// The density of the accelerometer's walking bias, m/s² per √s.
    pub accelerometer_bias_walk: f64,
    /// The density of the accelerometer's white noise, m/s² per √Hz: a reading's σ is this
    /// times √hz.
    pub accelerometer_noise_density: f64,
    /// The gyroscope's constant bias is drawn from minus this to this, rad/s.
    pub gyroscope_bias_range: f64,
    /// The density of the gyroscope's walking bias, rad/s per √s.
    pub gyroscope_bias_walk: f64,
    /// The density of the gyroscope's white noise, rad/s per √Hz: a reading's σ is this times
    /// √hz.
    pub gyroscope_noise_density: f64,
}

impl Default for ImuSettings {
    /// White noise and the accelerometer's bias walk are ROSflight's standalone simulator's, at
    /// its 400 Hz: σ 0.2 m/s² and 0.0226 rad/s a reading, and a walk of 1e-5 m/s² a reading.
    ///
    /// The rest are this crate's. The reference's gyroscope bias does not wander; this one walks
    /// at 2e-5 rad/s per √s, near the ADIS16448's 1.94e-5 that the EuRoC data set gives (PX4's
    /// simulator uses 3.9e-5). Its biases are what a calibration at rest leaves, 0.05 m/s² and
    /// 0.005 rad/s: the reference draws them from 0.6 m/s² and 0.25 rad/s, and its firmware
    /// calibrates them out before any estimator sees them. There is no firmware here. The README
    /// shows the conversions.
    fn default() -> Self {
        Self {
            mount: 0,
            hz: 400.0,
            seed: 0,
            accelerometer_bias_range: 0.05,
            accelerometer_bias_walk: 2e-4,
            accelerometer_noise_density: 0.01,
            gyroscope_bias_range: 0.005,
            gyroscope_bias_walk: 2e-5,
            gyroscope_noise_density: 0.00113,
        }
    }
}

impl ImuSettings {
    /// Why these settings make no IMU, if they do not.
    pub fn check(&self) -> Result<(), String> {
        check_riding(self.mount, self.hz)?;
        let errors = [
            ("accelerometer_bias_range", self.accelerometer_bias_range),
            ("accelerometer_bias_walk", self.accelerometer_bias_walk),
            ("accelerometer_noise_density", self.accelerometer_noise_density),
            ("gyroscope_bias_range", self.gyroscope_bias_range),
            ("gyroscope_bias_walk", self.gyroscope_bias_walk),
            ("gyroscope_noise_density", self.gyroscope_noise_density),
        ];
        errors.into_iter().try_for_each(|(name, value)| not_negative(name, value))
    }
}

/// An IMU riding a mount: it reads the mean of the mount's specific force and rates over the time
/// since its reading before, each with its errors.
#[derive(Debug, Clone)]
pub struct Imu {
    settings: ImuSettings,
    clock: Clock,
    /// What the mount felt and how it turned since the last reading.
    since_reading: Mean,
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
            bias: constant_bias(settings.accelerometer_bias_range, Stream::new(seed, Process::AccelerometerBias)),
            walk: RandomWalk::new(settings.accelerometer_bias_walk, Stream::new(seed, Process::AccelerometerWalk)),
            noise: WhiteNoise::new(
                settings.accelerometer_noise_density,
                hz,
                Stream::new(seed, Process::AccelerometerNoise),
            ),
        };
        let gyroscope = Errors {
            bias: constant_bias(settings.gyroscope_bias_range, Stream::new(seed, Process::GyroscopeBias)),
            walk: RandomWalk::new(settings.gyroscope_bias_walk, Stream::new(seed, Process::GyroscopeWalk)),
            noise: WhiteNoise::new(settings.gyroscope_noise_density, hz, Stream::new(seed, Process::GyroscopeNoise)),
        };
        Self { settings, clock: Clock::new(hz), since_reading: Mean::default(), accelerometer, gyroscope }
    }

    /// What it reads of a body's `mounts`, if a reading is due, with their time: the mean of what
    /// the mount felt and how it turned since the reading before, with its errors.
    ///
    /// Each mounts says what its mount felt and how it turned over its world's step, as a mean,
    /// and is taken to hold for the time since the mounts heard before it: after a gap, for all
    /// of the gap, of which it is all that is known. The first reading is what the first mounts
    /// heard says. Mounts from before those heard last are from a world that started again, and
    /// start the IMU again, as a new IMU of the same settings. A body without its mount, or a
    /// mount whose numbers are not all finite, is refused, and changes nothing.
    pub fn read(&mut self, mounts: &wire::Mounts) -> Result<Option<wire::Imu>, String> {
        let mount = ride(mounts, self.settings.mount)?;
        if self.clock.went_back(mount.time) {
            *self = Self::start(self.settings);
        }
        self.since_reading.add(&mount, self.clock.since_heard(mount.time));
        let Some(dt) = self.clock.tick(mount.time) else { return Ok(None) };
        let Mean { specific_force, rates, .. } = std::mem::take(&mut self.since_reading);
        let acceleration = specific_force + self.accelerometer.step(dt);
        let angular_rate = rates + self.gyroscope.step(dt);
        Ok(Some(wire::Imu {
            time: mount.time,
            acceleration: acceleration.to_array(),
            angular_rate: angular_rate.to_array(),
        }))
    }
}

/// The mean of what a mount felt and of how it turned, each mounts weighed by the time it holds
/// for.
#[derive(Debug, Clone, Copy, Default)]
struct Mean {
    specific_force: DVec3,
    rates: DVec3,
    /// The seconds it is the mean over.
    seconds: f64,
}

impl Mean {
    /// Take in what `mount` says it felt and how it turned, as holding for `seconds`. The mean
    /// is kept as it goes, rather than summed and divided at the end, so that a mount that feels
    /// and turns the same throughout is read as exactly that.
    fn add(&mut self, mount: &wire::Motion, seconds: f64) {
        let (specific_force, rates) = (DVec3::from_array(mount.specific_force), DVec3::from_array(mount.rates));
        if self.seconds == 0.0 {
            *self = Self { specific_force, rates, seconds };
            return;
        }
        self.seconds += seconds;
        let share = seconds / self.seconds;
        self.specific_force += (specific_force - self.specific_force) * share;
        self.rates += (rates - self.rates) * share;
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
