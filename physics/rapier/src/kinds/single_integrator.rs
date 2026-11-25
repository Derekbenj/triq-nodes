//! `single_integrator`: a ball that moves at the velocity it hears.
use super::Kind;
use crate::Settings;
use crate::held::{Held, Now};
use crate::world::Start;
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

    fn make(settings: &model::Settings) -> Result<(Blueprint, ()), String> {
        Ok((model::blueprint(settings)?, ()))
    }

    /// Its velocity is what it hears, and nothing heard is standing still: it starts still, and no
    /// other speed is taken.
    fn start(settings: &Settings<model::Settings>, memory: ()) -> Result<(Start, ()), String> {
        if settings.speed != 0.0 {
            let speed = settings.speed;
            return Err(format!(
                "speed is {speed}: a single integrator goes at the velocity it hears, and starts still"
            ));
        }
        Ok((settings.level_start(), memory))
    }

    fn hear(ports: &SingleIntegratorPorts, heard: &mut Held<wire::Velocity>, step: u64) -> triq::Result {
        heard.listen(&ports.velocity, step)
    }

    fn told(heard: &Held<wire::Velocity>, now: Now) -> bool {
        heard.lately(now).is_some()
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
