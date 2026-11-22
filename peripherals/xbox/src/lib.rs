//! Xbox-style controllers as triq nodes.
//!
//! A program asks this crate for two things, and each is one call:
//!
//! - [`offer`] puts `xbox` nodes on the program's runtime. Each publishes
//!   what one controller is doing, as `triq_message_types::XboxState`. It
//!   needs the `sdl` feature, which reads real controllers.
//! - [`views`] adds the view of that message, `controller_view`, to the
//!   program's window of views. It needs the `views` feature.
//!
//! The two programs that come with the crate do one each.
//!
//! [`Controllers`] is the nodes, whatever the controllers are read with:
//! `SdlPads` for real ones, a pretend set in tests. The message and its view
//! are in `triq-message-types`, where whoever hears a controller finds them.
mod controllers;
#[cfg(feature = "sdl")]
mod sdl;

pub use controllers::{ControllerParams, ControllerPorts, Controllers, Device, FACTORY, Pads};
#[cfg(feature = "sdl")]
pub use sdl::SdlPads;

/// Offer the game controllers this machine sees as `xbox` nodes of `runtime`.
///
/// Call it on the program's main thread, and keep that thread for what it
/// returns: [`Controllers::run`] to the end of the program, or
/// [`Controllers::step`] from a loop of the program's own. SDL allows no
/// other thread, which is why these nodes are not run by triq's.
#[cfg(feature = "sdl")]
pub fn offer(runtime: &triq::Runtime) -> triq::Result<Controllers<'_, SdlPads>> {
    Controllers::new(runtime, SdlPads::new()?)
}

/// Add the view of what this crate sends to a window of views:
/// `controller_view`, which draws a controller's sticks, triggers and buttons.
#[cfg(feature = "views")]
pub fn views(views: &mut triq_views::Views) -> triq::Result {
    triq_message_types::controller_view(views)
}
