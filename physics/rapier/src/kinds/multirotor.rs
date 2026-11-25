//! `multirotor`: a body with rotors, which make the wrench it hears on top of the throttles it
//! hears, each for as long as it is heard.
use super::Kind;
use crate::held::{Held, Now};
use glam::DVec3;
use triq::{Input, Output, Ports};
use triq_message_types::{self as wire, Mounts, ROTORS, shapes};
use triq_models::{Actuation, Blueprint, Motion, Wrench, multirotor as model};

#[derive(Ports)]
pub struct MultirotorPorts {
    pub wrench: Input<wire::Wrench>,
    pub rotors: Input<wire::Rotors>,
    #[port(subscribers = 32)]
    pub state: Output<wire::Motion>,
    #[port(subscribers = 32)]
    pub mounts: Output<Mounts>,
}

pub struct Multirotor;

/// What a multirotor last heard on each of its inputs.
#[derive(Default)]
pub struct Heard {
    wrench: Held<wire::Wrench>,
    rotors: Held<wire::Rotors>,
}

impl Kind for Multirotor {
    const NAME: &'static str = crate::MULTIROTOR;
    const SHAPE: u32 = shapes::MULTIROTOR;
    type Ports = MultirotorPorts;
    type Model = model::Settings;
    type Heard = Heard;
    /// Its rotors' speeds, and how they share out a wrench.
    type Memory = model::State;

    fn make(settings: &model::Settings) -> Result<(Blueprint, model::State), String> {
        Ok((model::blueprint(settings)?, model::State::new(settings)?))
    }

    /// Its rotors keep turning as they were, if it has as many as before: how fast they turn is
    /// part of how it moves.
    fn carry(remembered: &model::State, mut memory: model::State) -> model::State {
        if remembered.speeds.len() == memory.speeds.len() {
            memory.speeds.clone_from(&remembered.speeds);
        }
        memory
    }

    fn hear(ports: &MultirotorPorts, heard: &mut Heard, step: u64) -> triq::Result {
        heard.wrench.listen(&ports.wrench, step)?;
        heard.rotors.listen(&ports.rotors, step)
    }

    fn told(heard: &Heard, now: Now) -> bool {
        heard.wrench.lately(now).is_some() || heard.rotors.lately(now).is_some()
    }

    fn drive(
        settings: &model::Settings,
        state: &mut model::State,
        heard: &Heard,
        now: Now,
        motion: &Motion,
        dt: f64,
    ) -> Actuation {
        let wrench = heard
            .wrench
            .lately(now)
            .map(|wrench| Wrench { force: DVec3::from_array(wrench.force), torque: DVec3::from_array(wrench.torque) });
        // As many throttles as it says it has, and room for.
        let rotors = heard.rotors.lately(now).map(|rotors| &rotors.throttle[..(rotors.count as usize).min(ROTORS)]);
        model::step(settings, state, motion, &model::Command { wrench, rotors }, dt)
    }

    fn outputs(ports: &MultirotorPorts) -> (&Output<wire::Motion>, &Output<Mounts>) {
        (&ports.state, &ports.mounts)
    }
}
