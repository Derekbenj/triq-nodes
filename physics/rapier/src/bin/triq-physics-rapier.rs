//! `triq-physics-rapier [runtime name]`: a runtime with a physics world, which offers a kind of
//! body for each model and steps them at 400 Hz until it is asked to stop.
use triq::Runtime;
use triq_physics_rapier::{
    DOUBLE_INTEGRATOR, FIXED_WING, MULTIROTOR, SINGLE_INTEGRATOR, UNICYCLE, WORLD, WorldSettings, offer,
};

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "physics".into());
    let runtime = Runtime::new(&name)?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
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
