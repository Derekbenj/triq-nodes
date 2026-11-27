//! `triq-algorithm-path-planners [--runtime <name>]`: a runtime that offers `path_planner` nodes.
//! Each sends the mission its settings are on `mission`, once a second.
use triq::Runtime;
use triq_algorithm_path_planners::PLANNER;

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-algorithm-path-planners [--runtime <name>]
  a runtime that offers path_planner nodes
  --runtime <name>  what its runtime is called: path-planners, unless another is given
                    a name alone says the same
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    // Its runtime is called what follows `--runtime`, or a name that stands alone.
    let name = std::env::args().skip(1).find(|told| told != "--runtime").unwrap_or_else(|| "path-planners".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_path_planners::offer(&rt)?;
    println!("runtime {name} offers {PLANNER}");
    println!(
        "  triq spawn {name} {PLANNER} planner --params '{{\"waypoints\": [{{\"position\": [4, 0, -2]}}, {{\"position\": [4, 4, -2]}}]}}'"
    );
    println!("  triq connect {name}/planner/mission <manager>/mission");
    rt.wait();
    Ok(())
}
