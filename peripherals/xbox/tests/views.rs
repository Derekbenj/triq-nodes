//! What this crate adds to a window of views: the view of the message it sends.
use triq::Runtime;
use triq_message_types::{CONTROLLER_VIEW, DEPTH_VIEW, FRAME_VIEW, POSE_VIEW};
use triq_views::Views;

/// A window of views with nothing in it yet, as `triq_views::run` hands one to a program.
fn window(tag: &str) -> triq::Result<Views> {
    Ok(Views::new(Runtime::new(&format!("xw{}-{tag}", std::process::id()))?, &egui::Context::default()))
}

/// The kinds of view a window offers, which is how the workbench comes to list them.
fn kinds(views: &Views) -> Vec<String> {
    views.runtime().inventory().factories.into_iter().map(|factory| factory.kind).collect()
}

#[test]
fn the_crate_adds_the_view_of_a_controller_to_a_window_of_views() -> triq::Result {
    // A program with a window of views asks each crate it uses for its views. This one sends
    // what a controller is doing, and that is what it has a view of.
    let mut views = window("own")?;
    triq_peripheral_xbox::views(&mut views)?;
    assert_eq!(kinds(&views), [CONTROLLER_VIEW]);

    // A window that has the view already, from another crate that was asked first, is none the worse.
    let mut views = window("after")?;
    triq_message_types::views(&mut views)?;
    triq_peripheral_xbox::views(&mut views)?;
    assert_eq!(kinds(&views), [CONTROLLER_VIEW, DEPTH_VIEW, FRAME_VIEW, POSE_VIEW]);
    Ok(())
}
