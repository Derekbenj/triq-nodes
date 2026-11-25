//! `triq-algorithm-viewpoints [runtime name]`: a runtime that offers `chase` and `shown` nodes.
use triq::Runtime;
use triq_algorithm_viewpoints::{CHASE, SHOWN};

fn main() -> triq::Result {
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
