//! `unicycle`: a box held to the ground, driven by its tyres at the speed and turn it hears.
use super::Kind;
use crate::held::{Held, Now};
use triq::{Input, Output, Ports};
use triq_message_types::{self as wire, Mounts, shapes};
use triq_models::{Actuation, Blueprint, Motion, unicycle as model};

#[derive(Ports)]
pub struct UnicyclePorts {
    pub drive: Input<wire::Drive>,
    #[port(subscribers = 32)]
    pub state: Output<wire::Motion>,
    #[port(subscribers = 32)]
    pub mounts: Output<Mounts>,
}

pub struct Unicycle;

impl Kind for Unicycle {
    const NAME: &'static str = crate::UNICYCLE;
    const SHAPE: u32 = shapes::UNICYCLE;
    type Ports = UnicyclePorts;
    type Model = model::Settings;
    type Heard = Held<wire::Drive>;
    type Memory = ();

    fn make(settings: &model::Settings) -> Result<(Blueprint, ()), String> {
        Ok((model::blueprint(settings)?, ()))
    }

    fn hear(ports: &UnicyclePorts, heard: &mut Held<wire::Drive>, step: u64) -> triq::Result {
        heard.listen(&ports.drive, step)
    }

    fn told(heard: &Held<wire::Drive>, now: Now) -> bool {
        heard.lately(now).is_some()
    }

    fn drive(
        settings: &model::Settings,
        _: &mut (),
        heard: &Held<wire::Drive>,
        now: Now,
        motion: &Motion,
        dt: f64,
    ) -> Actuation {
        let told = heard.lately(now).map(|drive| model::Command { speed: drive.speed, turn_rate: drive.turn_rate });
        model::drive(settings, motion, told.as_ref(), dt)
    }

    fn outputs(ports: &UnicyclePorts) -> (&Output<wire::Motion>, &Output<Mounts>) {
        (&ports.state, &ports.mounts)
    }
}
