//! `fixed_wing`: an aircraft pushed by the air and its propeller, its surfaces and throttle set as
//! it hears.
use super::Kind;
use crate::Settings;
use crate::held::{Held, Now};
use crate::world::{GRAVITY, Start};
use glam::{DQuat, DVec3};
use triq::{Input, Output, Ports};
use triq_message_types::{self as wire, Mounts, shapes};
use triq_models::{Actuation, Blueprint, Motion, fixed_wing as model};

#[derive(Ports)]
pub struct FixedWingPorts {
    pub surfaces: Input<wire::Surfaces>,
    #[port(subscribers = 32)]
    pub state: Output<wire::Motion>,
    #[port(subscribers = 32)]
    pub mounts: Output<Mounts>,
}

pub struct FixedWing;

impl Kind for FixedWing {
    const NAME: &'static str = crate::FIXED_WING;
    const SHAPE: u32 = shapes::FIXED_WING;
    type Ports = FixedWingPorts;
    type Model = model::Settings;
    type Heard = Held<wire::Surfaces>;
    /// Where its surfaces are.
    type Memory = model::State;

    fn make(settings: &model::Settings) -> Result<(Blueprint, model::State), String> {
        Ok((model::blueprint(settings)?, model::State::new(settings)?))
    }

    /// At a speed it starts trimmed for it, against the world's gravity: pitched, banked and going
    /// as its trim is, turned to its yaw, with its surfaces where the trim holds them. A speed it
    /// cannot be trimmed at is refused with the trim's reason. At 0 it starts as any body does,
    /// level and still.
    fn start(settings: &Settings<model::Settings>, memory: model::State) -> Result<(Start, model::State), String> {
        if settings.speed == 0.0 {
            return Ok((settings.level_start(), memory));
        }
        let trim = model::trim(&settings.model, settings.speed, GRAVITY)?;
        // The trim faces north, from the origin.
        let facing = DQuat::from_rotation_z(settings.yaw);
        let start = Start {
            position: DVec3::from_array(settings.position),
            attitude: facing * trim.motion.attitude,
            velocity: facing * trim.motion.velocity,
        };
        Ok((start, trim.state))
    }

    /// Its wing is wider than its fuselage, which is all it collides as: it is drawn as large as
    /// the longer of its span and its length.
    fn size(settings: &model::Settings, _: &Blueprint) -> f64 {
        settings.wing_span.max(settings.length)
    }

    /// Its surfaces are where they were: new settings do not move them.
    fn carry(remembered: &model::State, _: model::State) -> model::State {
        *remembered
    }

    fn hear(ports: &FixedWingPorts, heard: &mut Held<wire::Surfaces>, step: u64) -> triq::Result {
        heard.listen(&ports.surfaces, step)
    }

    fn told(heard: &Held<wire::Surfaces>, now: Now) -> bool {
        heard.lately(now).is_some()
    }

    fn drive(
        settings: &model::Settings,
        state: &mut model::State,
        heard: &Held<wire::Surfaces>,
        now: Now,
        motion: &Motion,
        dt: f64,
    ) -> Actuation {
        let told = heard.lately(now).map(|surfaces| model::Command {
            aileron: surfaces.aileron,
            elevator: surfaces.elevator,
            rudder: surfaces.rudder,
            throttle: surfaces.throttle,
        });
        model::step(settings, state, motion, told.as_ref(), dt)
    }

    fn outputs(ports: &FixedWingPorts) -> (&Output<wire::Motion>, &Output<Mounts>) {
        (&ports.state, &ports.mounts)
    }
}
