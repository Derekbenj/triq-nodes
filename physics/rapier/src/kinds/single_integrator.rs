//! `single_integrator`: a ball that moves at the velocity it hears.
use super::Kind;
use crate::held::{Held, Now};
use glam::DVec3;
use triq::{Input, Output, Ports};
use triq_message_types::{self as wire, Mounts, shapes};
use triq_models::{Actuation, Blueprint, Motion, single_integrator as model};

#[derive(Ports)]
pub struct SingleIntegratorPorts {
    pub velocity: Input<wire::Velocity>,
    #[port(subscribers = 32)]
    pub state: Output<wire::Motion>,
    #[port(subscribers = 32)]
    pub mounts: Output<Mounts>,
}

pub struct SingleIntegrator;

impl Kind for SingleIntegrator {
    const NAME: &'static str = crate::SINGLE_INTEGRATOR;
    const SHAPE: u32 = shapes::BALL;
    type Ports = SingleIntegratorPorts;
    type Model = model::Settings;
    type Heard = Held<wire::Velocity>;
    type Memory = ();

    fn model(settings: &model::Settings) -> Result<(Blueprint, ()), String> {
        Ok((model::blueprint(settings)?, ()))
    }

    fn hear(ports: &SingleIntegratorPorts, heard: &mut Held<wire::Velocity>, step: u64) -> triq::Result {
        heard.listen(&ports.velocity, step)
    }

    fn drive(_: &model::Settings, _: &mut (), heard: &Held<wire::Velocity>, now: Now, _: &Motion, _: f64) -> Actuation {
        let told = heard.lately(now).map(|velocity| model::Command {
            linear: DVec3::from_array(velocity.linear),
            angular: DVec3::from_array(velocity.angular),
        });
        model::drive(told.as_ref())
    }

    fn outputs(ports: &SingleIntegratorPorts) -> (&Output<wire::Motion>, &Output<Mounts>) {
        (&ports.state, &ports.mounts)
    }
}
