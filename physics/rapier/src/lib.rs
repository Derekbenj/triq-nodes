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
//! | `fixed_wing` | `surfaces` | `triq_models::fixed_wing::Settings` |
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

pub use physics::{ATTENTION, Answer, Attention, CATCH_UP, Physics, next_step, step_takes};

use serde::{Deserialize, Serialize};
use std::ops::RangeInclusive;
use triq_message_types::MOUNTS;
use triq_models::mount::Mount;
use world::Start;

/// The kinds of body, as a program asks for one.
pub const SINGLE_INTEGRATOR: &str = "single_integrator";
pub const DOUBLE_INTEGRATOR: &str = "double_integrator";
pub const UNICYCLE: &str = "unicycle";
pub const MULTIROTOR: &str = "multirotor";
pub const FIXED_WING: &str = "fixed_wing";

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
    /// How many steps it takes a second: from 1 to 10,000.
    pub rate_hz: f64,
    /// How many seconds of its time [`Physics::run`] steps through in a second of the wall
    /// clock: 1 by default, the wall clock's own pace, and more than 0 to 1,000. Whatever drives
    /// its bodies then has a step's time over this to answer each step in. While a person has
    /// lately changed something on its runtime, a world faster than the wall clock keeps the wall
    /// clock's pace ([`ATTENTION`]).
    pub speed: f64,
}

/// The steps a second a world may take: slower is not a simulation, and faster is a step of
/// 100 µs, which nothing here needs and the wall clock barely times.
const RATES: RangeInclusive<f64> = 1.0..=10_000.0;

/// How far from the world's origin a body may be asked to start, along any axis, in metres: a
/// thousand kilometres, where a number still holds a place to a ten-billionth of a metre.
const FARTHEST: f64 = 1e6;

/// The most seconds of its time a world may be asked to step through in a second of the wall
/// clock.
const FASTEST: f64 = 1000.0;

impl Default for WorldSettings {
    fn default() -> Self {
        Self { rate_hz: 400.0, speed: 1.0 }
    }
}

impl WorldSettings {
    /// Why these cannot be a world's settings, if they cannot.
    pub fn check(&self) -> Result<(), String> {
        let (rate_hz, speed) = (self.rate_hz, self.speed);
        if !RATES.contains(&rate_hz) {
            return Err(format!("rate_hz is {rate_hz}: it must be from {} to {}", RATES.start(), RATES.end()));
        }
        if !(speed > 0.0 && speed <= FASTEST) {
            return Err(format!("speed is {speed}: it must be more than 0, and no more than {FASTEST}"));
        }
        Ok(())
    }
}

/// A body's settings: where it starts and how fast, how long it acts on what it heard, where its
/// mounts are, and its model's own settings, `M`. They may change while it runs, and new ones
/// replace them whole: what new settings leave out is its default again, so a change carries
/// `position`, `yaw`, `speed` and `model` as they are.
///
/// A new start puts it there, moving at its speed, with what its model remembers as at the start.
/// New settings for its model make it again where it is, moving as it is, with what its model
/// remembered that still fits: a multirotor keeps its rotors turning if it has as many, and a
/// fixed wing its surfaces where they are.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings<M> {
    /// Where it starts, in metres from the world's origin: north, east and down, each within 1e6.
    /// A body held to the ground starts on it whatever down says, and one that collides with the
    /// ground starts on it rather than in it. One that would start inside another starts east of
    /// it.
    pub position: [f64; 3],
    /// Radians: which way it faces at the start, to the right of north. It starts level, but for a
    /// fixed wing at a speed, which starts pitched and banked as its trim is.
    pub yaw: f64,
    /// Metres a second, 0 or more: how fast it goes at the start, the way it faces. A fixed wing
    /// at more than 0 starts trimmed for it, and at a speed it cannot be trimmed at is no body. A
    /// single integrator, which goes at the velocity it hears and stands still hearing none, is
    /// given no speed but 0.
    pub speed: f64,
    /// Whether it hangs where it starts: gravity does not pull it until its model is first told
    /// something, as if it hung from a hook that lets go when it is first driven. It stays where
    /// it is put, and feels what a body standing there would, its weight carried. It is how a
    /// vehicle is started in the air: whatever flies it takes its weight when it is ready to. A
    /// new start hangs it again, and settings that say it does not hang let it go.
    pub hangs: bool,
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
        Self {
            position: [0.0; 3],
            yaw: 0.0,
            speed: 0.0,
            hangs: false,
            timeout: 0.25,
            mounts: Vec::new(),
            model: M::default(),
        }
    }
}

impl<M> Settings<M> {
    /// Why these cannot be a body's settings, if they cannot. The model's own are checked by its
    /// blueprint.
    pub fn check(&self) -> Result<(), String> {
        if !self.position.iter().all(|along| along.abs() <= FARTHEST) {
            return Err(format!("position {:?} must be within {FARTHEST} m of the origin each way", self.position));
        }
        if !self.yaw.is_finite() {
            return Err(format!("yaw is {}: it must be a number", self.yaw));
        }
        if !(self.speed >= 0.0 && self.speed.is_finite()) {
            return Err(format!("speed is {}: it must be a number, 0 or more", self.speed));
        }
        let waits = self.timeout > 0.0;
        if !waits {
            return Err(format!("timeout is {}: it must be more than 0", self.timeout));
        }
        if self.mounts.len() > MOUNTS {
            return Err(format!("{} mounts were given: a body has room for {MOUNTS}", self.mounts.len()));
        }
        Ok(())
    }

    /// Where it starts, level, facing its yaw and going forward at its speed: how a body starts
    /// unless its kind says otherwise.
    pub(crate) fn level_start(&self) -> Start {
        Start::level(self.position.into(), self.yaw, self.speed)
    }

    /// Its mounts, or one at its centre of mass if none were given.
    pub(crate) fn mounts(&self) -> Vec<Mount> {
        if self.mounts.is_empty() { vec![Mount::default()] } else { self.mounts.clone() }
    }
}
