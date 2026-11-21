//! `triq-algorithm-stereo-depth [runtime name]`: a runtime that offers `stereo_depth_cpu` nodes.
//! Each takes two cameras side by side, `left` on mount 0 and `right` on mount 1, and sends
//! `depth` in metres.
use triq::Runtime;
use triq_algorithm_stereo_depth::KIND;

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "depth-cpu".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_stereo_depth::offer(&rt)?;
    println!("runtime {name} offers {KIND}: matched on {} CPU threads", rayon::current_num_threads());
    println!("  triq spawn {name} {KIND} depth --params '{{\"disparities\": 64}}'");
    println!("  triq connect bevy/left/image {name}/depth/left");
    println!("  triq connect bevy/right/image {name}/depth/right");
    rt.wait();
    Ok(())
}
