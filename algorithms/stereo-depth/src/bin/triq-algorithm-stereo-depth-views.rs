//! `triq-algorithm-stereo-depth-views [--runtime <name>]`: a window that offers `depth_view` and
//! `frame_view` nodes, so a depth map can be seen beside the two pictures it came from. The
//! workbench creates and wires them like any other node.
use triq::Runtime;

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-algorithm-stereo-depth-views [--runtime <name>]
  a window that offers depth_view and frame_view nodes
  --runtime <name>  what its runtime is called: depth-views, unless another is given
                    a name alone says the same
  --help            say this, and do nothing else";

fn main() -> triq_views::eframe::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    // Its runtime is called what follows `--runtime`, or a name that stands alone.
    let name = std::env::args().skip(1).find(|told| told != "--runtime").unwrap_or_else(|| "depth-views".into());
    // Both kinds of view colour or scale large messages, which is work: they get two threads to share.
    triq_views::run(Runtime::builder(&name).pool("views", 2), triq_algorithm_stereo_depth::views)
}
