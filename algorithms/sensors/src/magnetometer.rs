//! A magnetometer: the earth's magnetic field along its mount's axes.
mod node;

pub use node::{MagnetometerNode, MagnetometerPorts};

use crate::noise::{GaussMarkov, Process, Stream};
use crate::riding::{Clock, check_riding, more_than_zero, not_negative, ride};
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};
use triq_message_types as wire;
use triq_models::earth::{self, Origin, Place};

/// A magnetometer's settings: the mount it rides, how often it reads, where and when the world
/// is, and its error, in tesla on each of the mount's axes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MagnetometerSettings {
    /// Which of the body's mounts it rides.
    pub mount: u32,
    /// Readings a second of the mounts' time.
    pub hz: f64,
    /// What decides its error: the same seed makes the same error.
    pub seed: u64,
    /// Where the world's origin is on the earth. The field is the one there, everywhere in the
    /// world. At the default origin the earth's changes by 25 nT a kilometre up, 8 a kilometre
    /// north and 3 a kilometre east: far less, near the origin, than the error below.
    pub origin: Origin,
    /// When the world is, in decimal years: 2026.5 is the middle of 2026. The magnetic model
    /// holds from the start of 2025 to the start of 2030.
    pub date: f64,
    /// The steady standard deviation of its error, a first-order Gauss–Markov process, in tesla.
    pub error_sigma: f64,
    /// Its error's time constant, in seconds.
    pub error_time_constant: f64,
}

impl Default for MagnetometerSettings {
    /// ROSflight's standalone simulator's magnetometer, at its 50 Hz: an error that steps as
    /// x ← e^(-kT)·x + T·s·n, with k = 7 /s and s = 3e-6 T, which has a time constant of 1/k and
    /// a steady σ of 121.4 nT. The README shows the conversion.
    ///
    /// The date is the magnetic model's own epoch, the start of 2025, where its coefficients are
    /// as measured rather than carried forward by their rates of change; and a default that is a
    /// fixed date, not today's, reads the same field whenever it runs.
    fn default() -> Self {
        Self {
            mount: 0,
            hz: 50.0,
            seed: 0,
            origin: Origin::default(),
            date: 2025.0,
            error_sigma: 1.2141e-7,
            error_time_constant: 1.0 / 7.0,
        }
    }
}

impl MagnetometerSettings {
    /// Why these settings make no magnetometer, if they do not; and if they do, the earth's field
    /// at the origin on the date, north, east and down.
    pub fn check(&self) -> Result<DVec3, String> {
        check_riding(self.mount, self.hz)?;
        self.origin.check()?;
        not_negative("error_sigma", self.error_sigma)?;
        more_than_zero("error_time_constant", self.error_time_constant)?;
        earth::magnetic_field(Place::from(self.origin), self.date)
            .map_err(|problem| format!("date is {}: {problem}", self.date))
    }
}

/// A magnetometer riding a mount.
#[derive(Debug, Clone)]
pub struct Magnetometer {
    settings: MagnetometerSettings,
    /// The earth's field at the origin on the date, north, east and down.
    field: DVec3,
    clock: Clock,
    error: GaussMarkov<3>,
}

impl Magnetometer {
    pub fn new(settings: MagnetometerSettings) -> Result<Self, String> {
        let field = settings.check()?;
        Ok(Self::start(settings, field))
    }

    /// A magnetometer that has read nothing yet, with its error as it is when it starts.
    fn start(settings: MagnetometerSettings, field: DVec3) -> Self {
        let MagnetometerSettings { hz, seed, error_sigma, error_time_constant, .. } = settings;
        let error =
            GaussMarkov::new([error_sigma; 3], error_time_constant, Stream::new(seed, Process::MagnetometerError));
        Self { settings, field, clock: Clock::new(hz), error }
    }

    /// What it reads of a body's `mounts`, if a reading is due, with their time.
    ///
    /// Mounts from before those heard last are from a world that started again, and start the
    /// magnetometer again, as a new magnetometer of the same settings. A body without its mount,
    /// or a mount whose numbers are not all finite or whose attitude's length is not a finite number
    /// more than 0, is refused, and changes nothing.
    pub fn read(&mut self, mounts: &wire::Mounts) -> Result<Option<wire::Magnetometer>, String> {
        let mount = ride(mounts, self.settings.mount)?;
        let attitude = DQuat::from_array(mount.attitude);
        // A length that overflows or underflows, as well as 0, leaves no turn to normalise.
        let length = attitude.length();
        if !(length.is_finite() && length > 0.0) {
            let index = self.settings.mount;
            return Err(format!(
                "mount {index} is not read: its attitude {:?} has a length of {length}",
                mount.attitude
            ));
        }
        if self.clock.went_back(mount.time) {
            *self = Self::start(self.settings, self.field);
        }
        let Some(dt) = self.clock.tick(mount.time) else { return Ok(None) };
        // The field along the world's axes, turned into the mount's.
        let field = (attitude / length).inverse() * self.field + DVec3::from_array(self.error.step(dt));
        Ok(Some(wire::Magnetometer { time: mount.time, field: field.to_array() }))
    }
}
