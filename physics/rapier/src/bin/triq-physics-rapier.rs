//! `triq-physics-rapier [runtime name] [--speed <times>]`: a runtime with a physics world, which
//! offers a kind of body for each model and steps them at 400 Hz until it is asked to stop, on the
//! wall clock or at so many times its pace.
use triq::Runtime;
use triq_physics_rapier::{
    DOUBLE_INTEGRATOR, FIXED_WING, MULTIROTOR, SINGLE_INTEGRATOR, UNICYCLE, WORLD, WorldSettings, offer,
};

fn main() -> triq::Result {
    let (mut name, mut speed) = ("physics".to_owned(), 1.0);
    let mut arguments = std::env::args().skip(1);
    while let Some(argument) = arguments.next() {
        match argument.as_str() {
            "--speed" => {
                let times = arguments.next().and_then(|times| times.parse().ok());
                speed = times.ok_or_else(|| {
                    triq::Error::Mismatch("--speed takes a number: how many times the wall clock's pace".into())
                })?;
            }
            _ => name = argument,
        }
    }
    let runtime = Runtime::new(&name)?;
    let mut physics = offer(&runtime, WorldSettings { speed, ..WorldSettings::default() })?;
    println!(
        "runtime {name} offers {SINGLE_INTEGRATOR}, {DOUBLE_INTEGRATOR}, {UNICYCLE}, {MULTIROTOR} and {FIXED_WING} bodies"
    );
    println!("  triq spawn {name} {MULTIROTOR} quad --params '{{\"position\": [0, 0, -1]}}'");
    println!("  triq spawn {name} {FIXED_WING} plane --params '{{\"position\": [0, 0, -100], \"speed\": 20}}'");
    println!(
        "  triq change {name}/quad '{{\"timeout\": 0.5}}'    # changes that setting and leaves the rest; triq set replaces them all"
    );
    println!("  triq connect {name}/{WORLD}/bodies bevy/bodies/bodies");
    physics.run()
}
