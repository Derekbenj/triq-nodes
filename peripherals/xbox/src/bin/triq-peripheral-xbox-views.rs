//! `triq-peripheral-xbox-views [runtime name]`: a window that offers `controller_view` nodes.
//!
//! The workbench creates and wires them like any other node: create one, drag
//! a controller's `state` to its input, and the controller is drawn here.
use triq::Runtime;

fn main() -> triq_views::eframe::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "xbox-views".into());
    triq_views::run(Runtime::builder(&name), triq_peripheral_xbox::views)
}
