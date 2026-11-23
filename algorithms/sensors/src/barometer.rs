//! A barometer: the pressure of the standard air at its mount's altitude, and its temperature.
mod node;

pub use node::{BarometerNode, BarometerPorts};

use crate::noise::{Process, RandomWalk, Stream, WhiteNoise, constant_bias};
use crate::riding::{Clock, check_riding, not_negative, ride};
use serde::{Deserialize, Serialize};
use triq_message_types as wire;
use triq_models::earth::{self, Origin};

/// A barometer's settings: the mount it rides, how often it reads, where the world's origin is,
/// and its errors, in pascals. Its temperature has none.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct BarometerSettings {
    /// Which of the body's mounts it rides.
    pub mount: u32,
    /// Readings a second of the mounts' time.
    pub hz: f64,
    /// What decides its errors: the same seed makes the same errors.
    pub seed: u64,
    /// Where the world's origin is on the earth. Only its altitude matters here.
    pub origin: Origin,
    /// Its constant bias is drawn from minus this to this, Pa.
    pub bias_range: f64,
    /// The density of its walking bias, Pa per √s.
    pub bias_walk: f64,
    /// The density of its white noise, Pa per √Hz: a reading's σ is this times √hz.
    pub noise_density: f64,
}

impl Default for BarometerSettings {
    /// ROSflight's standalone simulator's barometer, at its 100 Hz: white noise of σ 4 Pa a
    /// reading, a bias walk of 0.1 Pa a reading and a bias range of 500 Pa, some 48 m of altitude
    /// at the default origin, which an estimator takes out by anchoring its pressure where it
    /// starts. The README shows the conversion.
    fn default() -> Self {
        Self {
            mount: 0,
            hz: 100.0,
            seed: 0,
            origin: Origin::default(),
            bias_range: 500.0,
            bias_walk: 1.0,
            noise_density: 0.4,
        }
    }
}

impl BarometerSettings {
    /// Why these settings make no barometer, if they do not.
    pub fn check(&self) -> Result<(), String> {
        check_riding(self.mount, self.hz)?;
        self.origin.check()?;
        [("bias_range", self.bias_range), ("bias_walk", self.bias_walk), ("noise_density", self.noise_density)]
            .into_iter()
            .try_for_each(|(name, value)| not_negative(name, value))
    }
}

/// A barometer riding a mount.
#[derive(Debug, Clone)]
pub struct Barometer {
    settings: BarometerSettings,
    clock: Clock,
    bias: f64,
    walk: RandomWalk<1>,
    noise: WhiteNoise<1>,
}

impl Barometer {
    pub fn new(settings: BarometerSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self::start(settings))
    }

    /// A barometer that has read nothing yet, with its errors as they are when it starts.
    fn start(settings: BarometerSettings) -> Self {
        let BarometerSettings { hz, seed, .. } = settings;
        let [bias] = constant_bias(settings.bias_range, Stream::new(seed, Process::BarometerBias));
        Self {
            settings,
            clock: Clock::new(hz),
            bias,
            walk: RandomWalk::new(settings.bias_walk, Stream::new(seed, Process::BarometerWalk)),
            noise: WhiteNoise::new(settings.noise_density, hz, Stream::new(seed, Process::BarometerNoise)),
        }
    }

    /// What it reads of a body's `mounts`, if a reading is due, with their time.
    ///
    /// Mounts from before those heard last are from a world that started again, and start the
    /// barometer again, as a new barometer of the same settings. A body without its mount, or a
    /// mount whose numbers are not all finite, is refused, and changes nothing. A mount where the
    /// standard air does not hold is refused when a reading is due; the errors go on meanwhile.
    pub fn read(&mut self, mounts: &wire::Mounts) -> Result<Option<wire::Barometer>, String> {
        let mount = ride(mounts, self.settings.mount)?;
        if self.clock.went_back(mount.time) {
            *self = Self::start(self.settings);
        }
        let Some(dt) = self.clock.tick(mount.time) else { return Ok(None) };
        let [walk] = self.walk.step(dt);
        let [noise] = self.noise.sample();
        let air = earth::air(self.settings.origin.altitude - mount.position[2])?;
        Ok(Some(wire::Barometer {
            time: mount.time,
            pressure: air.pressure + (self.bias + walk + noise),
            temperature: air.temperature,
        }))
    }
}
