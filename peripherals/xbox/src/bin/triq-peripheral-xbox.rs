//! `triq-peripheral-xbox [runtime name]`: offers the controllers plugged into this machine as nodes.
//!
//! Create a node of kind `xbox` with settings `{"device": id}`, using an id
//! the factory advertises, and wire its `state` output wherever it is needed.
use triq::Runtime;

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "xbox".into());
    let runtime = Runtime::new(&name)?;
    let mut controllers = triq_peripheral_xbox::offer(&runtime)?;
    eprintln!("{name}: offering controllers as `xbox` nodes. Try `triq list`.");
    controllers.run()
}
