//! `triq-algorithm-stereo-depth [--runtime <name>]`: a runtime that offers `stereo_depth_cpu` nodes.
//! Each takes two cameras side by side, `left` on mount 0 and `right` on mount 1, and sends
//! `depth` in metres.
use triq::Runtime;
use triq_algorithm_stereo_depth::KIND;

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-algorithm-stereo-depth [--runtime <name>]
  a runtime that offers stereo_depth_cpu nodes
  --runtime <name>  what its runtime is called: depth-cpu, unless another is given
                    a name alone says the same
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    // Its runtime is called what follows `--runtime`, or a name that stands alone.
    let name = std::env::args().skip(1).find(|told| told != "--runtime").unwrap_or_else(|| "depth-cpu".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_stereo_depth::offer(&rt)?;
    println!("runtime {name} offers {KIND}: matched on {} CPU threads", rayon::current_num_threads());
    println!("  triq spawn {name} {KIND} depth --params '{{\"disparities\": 64}}'");
    println!("  triq connect bevy/left/image {name}/depth/left");
    println!("  triq connect bevy/right/image {name}/depth/right");
    rt.wait();
    Ok(())
}
