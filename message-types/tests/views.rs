//! Adding the views to a window of views: each alone, all of them, and each no more than once.
use triq::Runtime;
use triq_message_types::{CONTROLLER_VIEW, DEPTH_VIEW, FRAME_VIEW, POSE_VIEW};
use triq_views::Views;

/// A window of views with nothing in it yet, as `triq_views::run` hands one to a program.
fn window(tag: &str) -> triq::Result<Views> {
    Ok(Views::new(Runtime::new(&format!("mv{}-{tag}", std::process::id()))?, &egui::Context::default()))
}

/// The kinds of view a window offers, which is how the workbench comes to list them.
fn kinds(views: &Views) -> Vec<String> {
    views.runtime().inventory().factories.into_iter().map(|factory| factory.kind).collect()
}

#[test]
fn a_crate_adds_the_views_of_the_messages_it_sends_and_hears() -> triq::Result {
    // A crate with a controller wants to see controllers, and no more than that.
    let mut views = window("one")?;
    triq_message_types::controller_view(&mut views)?;
    assert_eq!(kinds(&views), [CONTROLLER_VIEW]);
    // One that makes depth maps from two cameras' pictures wants to see both.
    let mut views = window("two")?;
    triq_message_types::depth_view(&mut views)?;
    triq_message_types::frame_view(&mut views)?;
    assert_eq!(kinds(&views), [DEPTH_VIEW, FRAME_VIEW]);
    Ok(())
}

#[test]
fn several_crates_ask_for_a_view_and_the_window_has_it_once() -> triq::Result {
    // A depth map is looked at beside the pictures it came from, and a simulator's cameras are
    // looked at too: each of those crates asks for the view of a picture, in whatever order the
    // program asks them. The first to ask adds it, and the others find it there.
    let mut views = window("once")?;
    triq_message_types::frame_view(&mut views)?;
    triq_message_types::pose_view(&mut views)?;
    triq_message_types::depth_view(&mut views)?;
    triq_message_types::frame_view(&mut views)?;
    assert_eq!(kinds(&views), [DEPTH_VIEW, FRAME_VIEW, POSE_VIEW]);
    for add in [
        triq_message_types::controller_view,
        triq_message_types::depth_view,
        triq_message_types::frame_view,
        triq_message_types::pose_view,
    ] {
        add(&mut views)?;
        add(&mut views)?;
    }
    assert_eq!(kinds(&views), [CONTROLLER_VIEW, DEPTH_VIEW, FRAME_VIEW, POSE_VIEW]);
    Ok(())
}

#[test]
fn a_program_takes_every_view_there_is_in_one_call() -> triq::Result {
    let mut views = window("all")?;
    triq_message_types::views(&mut views)?;
    triq_message_types::views(&mut views)?;
    assert_eq!(kinds(&views), [CONTROLLER_VIEW, DEPTH_VIEW, FRAME_VIEW, POSE_VIEW]);
    Ok(())
}
