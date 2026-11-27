//! `triq-physics-rapier [--runtime <name>] [--speed <times>]`: a runtime with a physics world, which
//! offers a kind of body for each model and steps them at 400 Hz until it is asked to stop, on the
//! wall clock or at so many times its pace.
use triq::Runtime;
use triq_physics_rapier::{
    DOUBLE_INTEGRATOR, FIXED_WING, MULTIROTOR, SINGLE_INTEGRATOR, UNICYCLE, WORLD, WorldSettings, offer,
};

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-physics-rapier [--runtime <name>] [--speed <times>]
  a runtime with a physics world, which offers a kind of body for each model
  --runtime <name>  what its runtime is called: physics, unless another is given
                    a name alone says the same
  --speed <times>   the world at so many times the wall clock's pace: 1, unless told otherwise
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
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
            // The word says that the name follows: a name that stands alone is taken as well.
            "--runtime" => {}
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
