//! A rapier world whose bodies are triq nodes.
//!
//! A body is a node of the kind of its model. It is driven by what it hears, and sends how it
//! moves and how each of its mounts moves. The world sends the list of its bodies, for
//! whatever draws them.
pub mod world;
