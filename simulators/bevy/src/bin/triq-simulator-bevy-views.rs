//! `triq-simulator-bevy-views [runtime name]`: a window that offers `frame_view` and `pose_view` nodes.
//!
//! The workbench creates and wires them like any other node: create a frame
//! view, drag a camera's `image` to its input, and the picture is drawn here.
use triq::Runtime;

fn main() -> triq_views::eframe::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "bevy-views".into());
    // Frame views scale pictures down, which is work: they get two threads to share.
    triq_views::run(Runtime::builder(&name).pool("views", 2), triq_simulator_bevy::views)
}
