//! `triq-peripheral-xbox [runtime name]`: offers the controllers plugged into this machine as nodes.
//!
//! Create a node of kind `xbox` with settings `{"device": id}`, using an id
//! the factory advertises, and wire its `state` output wherever it is needed.
use triq::Runtime;

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-peripheral-xbox [runtime name]
  offers the game controllers plugged into this machine as xbox nodes
  runtime name      what its runtime is called: xbox, unless another is given
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    let name = std::env::args().nth(1).unwrap_or_else(|| "xbox".into());
    let runtime = Runtime::new(&name)?;
    let mut controllers = triq_peripheral_xbox::offer(&runtime)?;
    eprintln!("{name}: offering controllers as `xbox` nodes. Try `triq list`.");
    controllers.run()
}
