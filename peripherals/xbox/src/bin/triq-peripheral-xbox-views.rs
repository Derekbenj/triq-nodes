//! `triq-peripheral-xbox-views [runtime name]`: a window that offers `controller_view` nodes.
//!
//! The workbench creates and wires them like any other node: create one, drag
//! a controller's `state` to its input, and the controller is drawn here.
use triq::Runtime;

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-peripheral-xbox-views [runtime name]
  a window that offers controller_view nodes
  runtime name      what its runtime is called: xbox-views, unless another is given
  --help            say this, and do nothing else";

fn main() -> triq_views::eframe::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    let name = std::env::args().nth(1).unwrap_or_else(|| "xbox-views".into());
    triq_views::run(Runtime::builder(&name), triq_peripheral_xbox::views)
}
