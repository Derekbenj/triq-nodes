//! A rapier world whose bodies are triq nodes.
//!
//! A body is a node of the kind of its model, which the program hosting the world runs itself.
//! It is driven by what it hears, and sends how it moves, `state`, and how each place on it
//! where sensors and cameras sit moves, `mounts`. The world's own node, `world`, sends the list
//! of its bodies each step, for whatever draws them.
//!
//! | Kind | Hears | Its model's settings |
//! | --- | --- | --- |
//! | `single_integrator` | `velocity` | `triq_models::single_integrator::Settings` |
//! | `double_integrator` | `acceleration` | `triq_models::double_integrator::Settings` |
//! | `unicycle` | `drive` | `triq_models::unicycle::Settings` |
//! | `multirotor` | `wrench`, `rotors` | `triq_models::multirotor::Settings` |
//!
//! ```no_run
//! # fn main() -> triq::Result {
//! let runtime = triq::Runtime::new("physics")?;
//! let mut physics = triq_physics_rapier::offer(&runtime, Default::default())?;
//! physics.step()?; // as often as the program likes
//! # Ok(())
//! # }
//! ```
mod held;
mod kinds;
mod physics;
pub mod world;

pub use physics::{Physics, WorldPorts};

use serde::{Deserialize, Serialize};
use triq_message_types::MOUNTS;
use triq_models::mount::Mount;
use world::Start;

/// The kinds of body, as a program asks for one.
pub const SINGLE_INTEGRATOR: &str = "single_integrator";
pub const DOUBLE_INTEGRATOR: &str = "double_integrator";
pub const UNICYCLE: &str = "unicycle";
pub const MULTIROTOR: &str = "multirotor";

/// The world's own node, which sends the list of its bodies.
pub const WORLD: &str = "world";

/// Offer bodies of every kind on `runtime`, in a world with `settings`. The runtime is the
/// program's, which may offer other crates' kinds on it as well. What comes back is the world:
/// step it, from the program's own loop or with [`Physics::run`].
pub fn offer(runtime: &triq::Runtime, settings: WorldSettings) -> triq::Result<Physics<'_>> {
    Physics::new(runtime, settings)
}

/// A world's settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WorldSettings {
    /// How many steps it takes a second.
    pub rate_hz: f64,
}

impl Default for WorldSettings {
    fn default() -> Self {
        Self { rate_hz: 400.0 }
    }
}

impl WorldSettings {
    /// Why these cannot be a world's settings, if they cannot.
    pub fn check(&self) -> Result<(), String> {
        let rate_hz = self.rate_hz;
        if rate_hz > 0.0 && rate_hz.is_finite() {
            Ok(())
        } else {
            Err(format!("rate_hz is {rate_hz}: it must be more than 0"))
        }
    }
}

/// A body's settings: where it starts, how long it acts on what it heard, where its mounts are,
/// and its model's own settings, `M`. They may change while it runs.
///
/// A new start puts it there, at rest. New settings for its model make it again where it is,
/// moving as it is. Either way, what its model remembers starts again: a multirotor's rotors
/// start from still.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings<M> {
    /// Where it starts, in metres from the world's origin: north, east and down. A body held to
    /// the ground starts on it whatever down says, and one that collides with the ground starts
    /// on it rather than in it. One that would start inside another starts east of it.
    pub position: [f64; 3],
    /// Radians: which way it faces at the start, to the right of north. It starts level.
    pub yaw: f64,
    /// Seconds: something an input has not heard for this long is not there, and its model is
    /// told nothing. Counted in the world's steps, to the nearest step and at least one.
    pub timeout: f64,
    /// The places on it where sensors and cameras sit, in the order its `mounts` sends them: at
    /// most 8. None given is one at its centre of mass, facing its way.
    pub mounts: Vec<Mount>,
    /// Its model's own settings.
    pub model: M,
}

impl<M: Default> Default for Settings<M> {
    fn default() -> Self {
        Self { position: [0.0; 3], yaw: 0.0, timeout: 0.25, mounts: Vec::new(), model: M::default() }
    }
}

impl<M> Settings<M> {
    /// Why these cannot be a body's settings, if they cannot. The model's own are checked by its
    /// blueprint. A number that is not finite cannot arrive as JSON, so none is looked for here.
    pub fn check(&self) -> Result<(), String> {
        let waits = self.timeout > 0.0;
        if !waits {
            return Err(format!("timeout is {}: it must be more than 0", self.timeout));
        }
        if self.mounts.len() > MOUNTS {
            return Err(format!("{} mounts were given: a body has room for {MOUNTS}", self.mounts.len()));
        }
        Ok(())
    }

    /// Where it starts.
    pub(crate) fn start(&self) -> Start {
        Start { position: self.position.into(), yaw: self.yaw }
    }

    /// Its mounts, or one at its centre of mass if none were given.
    pub(crate) fn mounts(&self) -> Vec<Mount> {
        if self.mounts.is_empty() { vec![Mount::default()] } else { self.mounts.clone() }
    }
}
