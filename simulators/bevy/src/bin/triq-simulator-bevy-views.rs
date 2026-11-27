//! `triq-simulator-bevy-views [--runtime <name>]`: a window that offers `frame_view` and `pose_view` nodes.
//!
//! The workbench creates and wires them like any other node: create a frame
//! view, drag a camera's `image` to its input, and the picture is drawn here.
use triq::Runtime;

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-simulator-bevy-views [--runtime <name>]
  a window that offers frame_view and pose_view nodes
  --runtime <name>  what its runtime is called: bevy-views, unless another is given
                    a name alone says the same
  --help            say this, and do nothing else";

fn main() -> triq_views::eframe::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    // Its runtime is called what follows `--runtime`, or a name that stands alone.
    let name = std::env::args().skip(1).find(|told| told != "--runtime").unwrap_or_else(|| "bevy-views".into());
    // Frame views scale pictures down, which is work: they get two threads to share.
    triq_views::run(Runtime::builder(&name).pool("views", 2), triq_simulator_bevy::views)
}
