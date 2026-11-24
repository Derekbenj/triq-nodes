//! `triq-algorithm-path-managers [runtime name]`: a runtime that offers `path_manager` nodes.
//! Each hears how a vehicle moves on `estimate` and what to fly on `mission`, and sends where the
//! vehicle should be on `trajectory` and what it is doing on `navigation`.
use triq::Runtime;
use triq_algorithm_path_managers::MANAGER;

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "path-managers".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_path_managers::offer(&rt)?;
    println!("runtime {name} offers {MANAGER}");
    println!("  triq spawn {name} {MANAGER} manager --params '{{\"profile\": \"spline\"}}'");
    println!("  triq connect <world>/<body>/state {name}/manager/estimate");
    println!("  triq connect <planner>/mission {name}/manager/mission");
    println!("  triq connect {name}/manager/trajectory <follower>/trajectory");
    println!("  triq set {name}/manager '{{\"profile\": \"spline\", \"action\": \"land\"}}'");
    println!("Settings are replaced whole: a change says every setting that is not its default.");
    println!("Every settings message that says go_on goes on again.");
    rt.wait();
    Ok(())
}
