//! `double_integrator`: a weightless ball that accelerates as it hears.
use super::Kind;
use crate::held::{Held, Now};
use glam::DVec3;
use triq::{Input, Output, Ports};
use triq_message_types::{self as wire, Mounts, shapes};
use triq_models::{Actuation, Blueprint, Motion, double_integrator as model};

#[derive(Ports)]
pub struct DoubleIntegratorPorts {
    pub acceleration: Input<wire::Acceleration>,
    #[port(subscribers = 32)]
    pub state: Output<wire::Motion>,
    #[port(subscribers = 32)]
    pub mounts: Output<Mounts>,
}

pub struct DoubleIntegrator;

impl Kind for DoubleIntegrator {
    const NAME: &'static str = crate::DOUBLE_INTEGRATOR;
    const SHAPE: u32 = shapes::BALL;
    type Ports = DoubleIntegratorPorts;
    type Model = model::Settings;
    type Heard = Held<wire::Acceleration>;
    type Memory = ();

    fn make(settings: &model::Settings) -> Result<(Blueprint, ()), String> {
        Ok((model::blueprint(settings)?, ()))
    }

    fn hear(ports: &DoubleIntegratorPorts, heard: &mut Held<wire::Acceleration>, step: u64) -> triq::Result {
        heard.listen(&ports.acceleration, step)
    }

    fn told(heard: &Held<wire::Acceleration>, now: Now) -> bool {
        heard.lately(now).is_some()
    }

    fn drive(
        settings: &model::Settings,
        _: &mut (),
        heard: &Held<wire::Acceleration>,
        now: Now,
        motion: &Motion,
        _: f64,
    ) -> Actuation {
        let told = heard.lately(now).map(|acceleration| model::Command {
            linear: DVec3::from_array(acceleration.linear),
            angular: DVec3::from_array(acceleration.angular),
        });
        model::drive(settings, motion, told.as_ref())
    }

    fn outputs(ports: &DoubleIntegratorPorts) -> (&Output<wire::Motion>, &Output<Mounts>) {
        (&ports.state, &ports.mounts)
    }
}
