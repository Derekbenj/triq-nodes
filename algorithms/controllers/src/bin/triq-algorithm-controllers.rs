//! `triq-algorithm-controllers [runtime name]`: a runtime that offers `controller_cascade` nodes.
//! Each hears how a vehicle moves on `estimate` and what to hold on `command`, and sends the
//! `wrench` to hold it with.
use triq::Runtime;
use triq_algorithm_controllers::CASCADE;

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "controllers".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_controllers::offer(&rt)?;
    println!("runtime {name} offers {CASCADE}");
    println!("  triq spawn {name} {CASCADE} cascade --params '{{\"mass\": 3.5}}'");
    println!("  triq connect <world>/<body>/state {name}/cascade/estimate");
    println!("  triq connect <follower>/command {name}/cascade/command");
    println!("  triq connect {name}/cascade/wrench <world>/<body>/wrench");
    rt.wait();
    Ok(())
}
