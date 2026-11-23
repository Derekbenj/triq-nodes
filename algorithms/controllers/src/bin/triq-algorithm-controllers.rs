//! `triq-algorithm-controllers [runtime name]`: a runtime that offers the controllers and the
//! followers. A follower hears how a vehicle moves on `estimate` and where it should be on
//! `trajectory`, and tells a controller what to hold; a controller hears `estimate` and that, and
//! sends the `wrench` to hold it with.
use triq::Runtime;
use triq_algorithm_controllers::{CASCADE, FLATNESS_FOLLOWER, QUATERNION, TRAJECTORY_FOLLOWER};

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "controllers".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_controllers::offer(&rt)?;
    println!("runtime {name} offers {TRAJECTORY_FOLLOWER}, {CASCADE}, {FLATNESS_FOLLOWER} and {QUATERNION}");
    println!("  the first track: a trajectory follower and the cascade");
    println!("  triq spawn {name} {TRAJECTORY_FOLLOWER} follower --params '{{\"mass\": 3.5}}'");
    println!("  triq spawn {name} {CASCADE} cascade --params '{{\"mass\": 3.5}}'");
    println!("  triq connect <world>/<body>/state {name}/follower/estimate");
    println!("  triq connect <world>/<body>/state {name}/cascade/estimate");
    println!("  triq connect <path manager>/trajectory {name}/follower/trajectory");
    println!("  triq connect {name}/follower/command {name}/cascade/command");
    println!("  triq connect {name}/cascade/wrench <world>/<body>/wrench");
    println!("  the second: {FLATNESS_FOLLOWER} sends `attitude` to {QUATERNION}, wired the same way");
    rt.wait();
    Ok(())
}
