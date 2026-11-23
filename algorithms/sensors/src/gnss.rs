//! A satellite receiver: where its mount is on the earth, and how fast it goes over it.
mod node;

pub use node::{GnssNode, GnssPorts};

use crate::noise::{GaussMarkov, Process, Stream, WhiteNoise};
use crate::riding::{Clock, SLACK, check_riding, more_than_zero, not_negative, ride};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use triq_message_types::{self as wire, fixes};
use triq_models::earth::Origin;

/// The longest latency, in seconds. A receiver's own is some tens to a few hundred milliseconds,
/// and a second is more than any; so a receiver holds no more than a second of its readings.
const LONGEST_LATENCY: f64 = 1.0;

/// A receiver's settings: the mount it rides, how often it reads, where the world's origin is,
/// its errors, and how late its readings come.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct GnssSettings {
    /// Which of the body's mounts it rides.
    pub mount: u32,
    /// Readings a second of the mounts' time.
    pub hz: f64,
    /// What decides its errors: the same seed makes the same errors.
    pub seed: u64,
    /// Where the world's origin is on the earth: the same as an estimator's in the same world.
    pub origin: Origin,
    /// The steady standard deviation of its position's error, north and east each, in metres.
    /// The error is a first-order Gauss–Markov process on each axis, unrelated to the others.
    pub horizontal_sigma: f64,
    /// The same, down.
    pub vertical_sigma: f64,
    /// The position error's time constant, in seconds.
    pub error_time_constant: f64,
    /// The density of the white noise on its velocity north, east and down, in m/s per √Hz: a
    /// reading's σ is this times √hz.
    pub velocity_noise_density: f64,
    /// Seconds of the mounts' time between taking a reading and sending it, up to a second.
    pub latency: f64,
}

impl Default for GnssSettings {
    /// ROSflight's standalone simulator's receiver, at its 10 Hz: a position error that steps as
    /// x ← e^(-kT)·x + T·s·n, with k = 1/1100 /s and s = 0.21 north and east and 0.4 down, which
    /// has a time constant of 1100 s and a steady σ of 1.557 m and 2.967 m; and velocity noise of
    /// 0.01 m/s a reading. Its readings come at once. The README shows the conversion.
    fn default() -> Self {
        Self {
            mount: 0,
            hz: 10.0,
            seed: 0,
            origin: Origin::default(),
            horizontal_sigma: 1.5575,
            vertical_sigma: 2.9666,
            error_time_constant: 1100.0,
            velocity_noise_density: 0.003_162_3,
            latency: 0.0,
        }
    }
}

impl GnssSettings {
    /// Why these settings make no receiver, if they do not.
    pub fn check(&self) -> Result<(), String> {
        check_riding(self.mount, self.hz)?;
        self.origin.check()?;
        not_negative("horizontal_sigma", self.horizontal_sigma)?;
        not_negative("vertical_sigma", self.vertical_sigma)?;
        more_than_zero("error_time_constant", self.error_time_constant)?;
        not_negative("velocity_noise_density", self.velocity_noise_density)?;
        if !(0.0..=LONGEST_LATENCY).contains(&self.latency) {
            return Err(format!("latency is {} s: it must be from 0 to {LONGEST_LATENCY} s", self.latency));
        }
        Ok(())
    }
}

/// A receiver riding a mount.
#[derive(Debug, Clone)]
pub struct Gnss {
    settings: GnssSettings,
    clock: Clock,
    /// North, east and down, in metres.
    position_error: GaussMarkov<3>,
    velocity_noise: WhiteNoise<3>,
    /// Readings taken and not yet sent, oldest first.
    held: VecDeque<wire::Gnss>,
}

impl Gnss {
    pub fn new(settings: GnssSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self::start(settings))
    }

    /// A receiver that has read nothing yet, with its errors as they are when it starts.
    fn start(settings: GnssSettings) -> Self {
        let GnssSettings { hz, seed, horizontal_sigma, vertical_sigma, .. } = settings;
        let position_error = GaussMarkov::new(
            [horizontal_sigma, horizontal_sigma, vertical_sigma],
            settings.error_time_constant,
            Stream::new(seed, Process::GnssPositionError),
        );
        let velocity_noise =
            WhiteNoise::new(settings.velocity_noise_density, hz, Stream::new(seed, Process::GnssVelocityNoise));
        Self { settings, clock: Clock::new(hz), position_error, velocity_noise, held: VecDeque::new() }
    }

    /// What it sends when it hears a body's `mounts`: the readings `latency` old or older that it
    /// has not sent, oldest first, each with the time it was taken at. With no latency, that is
    /// the reading taken now, if one is due.
    ///
    /// Mounts from before those heard last are from a world that started again, and start the
    /// receiver again, as a new receiver of the same settings: what it held of the old world is
    /// dropped. A body without its mount, or a mount whose numbers are not all finite, is
    /// refused, and changes nothing. A mount the earth has no place for is refused when a reading
    /// is due; the errors go on meanwhile, and what is held waits for the next mounts.
    pub fn read(&mut self, mounts: &wire::Mounts) -> Result<Vec<wire::Gnss>, String> {
        let mount = ride(mounts, self.settings.mount)?;
        if self.clock.went_back(mount.time) {
            *self = Self::start(self.settings);
        }
        if let Some(dt) = self.clock.tick(mount.time) {
            let position = DVec3::from_array(mount.position) + DVec3::from_array(self.position_error.step(dt));
            let velocity = DVec3::from_array(mount.velocity) + DVec3::from_array(self.velocity_noise.sample());
            let place = self.settings.origin.place(position)?;
            self.held.push_back(wire::Gnss {
                time: mount.time,
                latitude: place.latitude,
                longitude: place.longitude,
                altitude: place.altitude,
                velocity: velocity.to_array(),
                fix: fixes::FULL,
            });
        }
        let due =
            self.held.iter().take_while(|reading| reading.time + self.settings.latency <= mount.time + SLACK).count();
        Ok(self.held.drain(..due).collect())
    }
}
