//! `triq-algorithm-viewpoints [runtime name]`: a runtime that offers `chase` and `shown` nodes.
use triq::Runtime;
use triq_algorithm_viewpoints::{CHASE, SHOWN};

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-algorithm-viewpoints [runtime name]
  a runtime that offers chase and shown nodes
  runtime name      what its runtime is called: viewpoints, unless another is given
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    let name = std::env::args().nth(1).unwrap_or_else(|| "viewpoints".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_viewpoints::offer(&rt)?;
    println!("runtime {name} offers {CHASE} and {SHOWN}");
    println!("  triq spawn {name} {CHASE} eye");
    println!("  triq connect <body or estimator>/<state or estimate> {name}/eye/motion");
    println!("  triq connect {name}/eye/mounts <camera>/mounts");
    println!("  triq spawn {name} {SHOWN} ghost --params '{{\"name\": \"estimate\"}}'");
    println!("  triq connect <estimator>/estimate {name}/ghost/motion");
    println!("  triq connect {name}/ghost/bodies <renderer>/bodies");
    rt.wait();
    Ok(())
}
