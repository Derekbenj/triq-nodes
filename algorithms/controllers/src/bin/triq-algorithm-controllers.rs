//! `triq-algorithm-controllers [--runtime <name>]`: a runtime that offers the controllers and the
//! followers. A follower hears how a vehicle moves on `estimate` and where it should be on
//! `trajectory`, and tells a controller what to hold; a controller hears `estimate` and that, and
//! sends the `wrench` to hold it with. A velocity commander flies a cascade from a game controller, and
//! a signal generator sends one a known signal to tune it with.
use triq::Runtime;
use triq_algorithm_controllers::{
    CASCADE, FLATNESS_FOLLOWER, PILOT_OVERRIDE, QUATERNION, SIGNAL_GENERATOR, TRAJECTORY_FOLLOWER, VELOCITY_COMMANDER,
};

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-algorithm-controllers [--runtime <name>]
  a runtime that offers the controllers and the followers of a flight stack
  --runtime <name>  what its runtime is called: controllers, unless another is given
                    a name alone says the same
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    // Its runtime is called what follows `--runtime`, or a name that stands alone.
    let name = std::env::args().skip(1).find(|told| told != "--runtime").unwrap_or_else(|| "controllers".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_controllers::offer(&rt)?;
    println!(
        "runtime {name} offers {TRAJECTORY_FOLLOWER}, {CASCADE}, {FLATNESS_FOLLOWER}, {QUATERNION}, {VELOCITY_COMMANDER}, {PILOT_OVERRIDE} and {SIGNAL_GENERATOR}"
    );
    println!("  the first track: a trajectory follower and the cascade");
    println!("  triq spawn {name} {TRAJECTORY_FOLLOWER} follower --params '{{\"mass\": 3.5}}'");
    println!("  triq spawn {name} {CASCADE} cascade --params '{{\"mass\": 3.5}}'");
    println!("  triq connect <world>/<body>/state {name}/follower/estimate");
    println!("  triq connect <world>/<body>/state {name}/cascade/estimate");
    println!("  triq connect <path manager>/trajectory {name}/follower/trajectory");
    println!("  triq connect {name}/follower/command {name}/cascade/command");
    println!("  triq connect {name}/cascade/wrench <world>/<body>/wrench");
    println!("  the second: {FLATNESS_FOLLOWER} sends `attitude` to {QUATERNION}, wired the same way");
    println!("  by hand, in the trajectory follower's place: a game controller and {VELOCITY_COMMANDER}");
    println!("  triq spawn {name} {VELOCITY_COMMANDER} pilot");
    println!("  triq connect <xbox>/<pad>/state {name}/pilot/controller");
    println!("  triq connect <world>/<body>/state {name}/pilot/estimate");
    println!("  triq connect {name}/pilot/command {name}/cascade/command");
    println!(
        "  by hand over a mission: {PILOT_OVERRIDE} between the follower and the cascade, the cascade wired to it alone"
    );
    println!("  triq spawn {name} {PILOT_OVERRIDE} pilot");
    println!("  triq connect {name}/follower/command {name}/pilot/mission");
    println!("  to tune a loop, in the same place: {SIGNAL_GENERATOR}, its settings the mode and the value");
    println!("  triq spawn {name} {SIGNAL_GENERATOR} signal --params '{{\"waveform\": \"square\"}}'");
    rt.wait();
    Ok(())
}
