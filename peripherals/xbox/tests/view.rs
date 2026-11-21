//! The controller view, drawn without a window, with a pretend controller sending to it.
//!
//! A view draws what it received, in the room it is given. The window says
//! where that is and what is written above it: here, side by side in two
//! columns, each under its name.
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{XboxState, buttons};
use triq_peripheral_xbox::{CONTROLLER_VIEW, ControllerViews};
use triq_views::Kind;

#[derive(Ports)]
struct Pad {
    state: Output<XboxState>,
}

fn shows(harness: &Harness<'_, ControllerViews>, label: &str) -> bool {
    harness.query_all_by_label(label).next().is_some()
}

/// Draw frames until `done` holds; false when two seconds pass first.
fn until(harness: &mut Harness<'_, ControllerViews>, done: impl Fn(&Harness<'_, ControllerViews>) -> bool) -> bool {
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        harness.step();
        if done(harness) || Instant::now() > deadline {
            return done(harness);
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// A window as a program would draw it: every view under its name, in the first two columns of three.
fn window(ui: &mut egui::Ui, views: &mut ControllerViews) {
    let names = views.names();
    ui.columns(3, |places| {
        for (place, name) in places.iter_mut().zip(&names) {
            place.strong(name);
            views.show(place, name);
        }
    });
}

fn held(buttons: u32) -> XboxState {
    XboxState { connected: true, buttons, ..Default::default() }
}

#[test]
fn a_controller_view_draws_the_newest_state_it_received() -> triq::Result {
    let rt = Runtime::new(&format!("xv{}", std::process::id()))?;
    let pad: Pad = rt.attach("pad")?;
    let mut harness = Harness::builder()
        .with_size(egui::vec2(700.0, 200.0))
        .wgpu()
        .build_ui_state(window, ControllerViews::new(&rt)?);
    harness.step();
    assert!(harness.state_mut().names().is_empty(), "there is no view until one is asked for");

    // A view is a node like any other: created from a factory, and wired by its input.
    rt.spawn_kind(CONTROLLER_VIEW, "watch", Placement::Dedicated, json!(null))?;
    rt.connect("pad/state", "watch/input")?;
    assert!(until(&mut harness, |harness| shows(harness, "watch") && shows(harness, "nothing received yet")));
    let node = rt.inventory().nodes.into_iter().find(|node| node.name == "watch").expect("the view's node");
    assert_eq!((node.kind.as_str(), node.inputs[0].port.message.to_string().as_str()), (CONTROLLER_VIEW, "XboxState"));

    let state =
        XboxState { left_x: 20_000, left_y: -30_000, right_trigger: 32_767, ..held(buttons::A | buttons::LEFT_BUMPER) };
    pad.state.send(state)?;
    assert!(until(&mut harness, |harness| shows(harness, "A LB")), "the buttons that are down are named");
    assert!(shows(&harness, "connected"));
    // A picture for a human to look at. Drawing it needs a GPU; without one the rest still stands.
    let picture = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("controller-view.png");
    match harness.render() {
        Ok(image) => image.save(&picture).map_err(|error| triq::Error::Other(error.to_string()))?,
        Err(reason) => eprintln!("no picture: {reason}"),
    }

    // Of several states that arrive between two frames, the newest is drawn.
    for buttons in [buttons::B, buttons::X, buttons::Y] {
        pad.state.send(held(buttons))?;
    }
    assert!(until(&mut harness, |harness| shows(harness, "Y")));
    pad.state.send(held(0))?;
    assert!(until(&mut harness, |harness| shows(harness, "no buttons")));

    // A controller that went away sends one all-zero state.
    pad.state.send(XboxState::default())?;
    assert!(until(&mut harness, |harness| shows(harness, "no controller")));

    // A paused view keeps what it shows.
    rt.pause("watch")?;
    assert!(until(&mut harness, |harness| shows(harness, "paused")));
    pad.state.send(held(buttons::START))?;
    harness.run_steps(5);
    assert!(!shows(&harness, "Start"));
    rt.resume("watch")?;
    assert!(until(&mut harness, |harness| shows(harness, "Start")));

    // A second view is drawn where the window puts it: here, in the next column. Each shows its own controller.
    rt.spawn_kind(CONTROLLER_VIEW, "watch2", Placement::Dedicated, json!(null))?;
    let other: Pad = rt.attach("other")?;
    rt.connect("other/state", "watch2/input")?;
    assert!(until(&mut harness, |harness| shows(harness, "watch2") && shows(harness, "nothing received yet")));
    other.state.send(held(buttons::X))?;
    assert!(until(&mut harness, |harness| shows(harness, "X")));
    let (first, second) = (harness.get_by_label("Start").rect(), harness.get_by_label("X").rect());
    assert!(second.left() > first.left() + 200.0 && second.top() == first.top(), "{first:?} {second:?}");
    assert_eq!(harness.state_mut().names(), ["watch", "watch2"], "in order of their names");

    rt.remove("watch")?;
    assert!(until(&mut harness, |harness| !shows(harness, "watch")));
    assert_eq!(harness.state_mut().names(), ["watch2"]);
    Ok(())
}

#[test]
fn the_crate_adds_its_kind_of_view_to_a_window_of_views() -> triq::Result {
    // A program with a window of views asks each crate for the kinds it has. This one has one.
    let rt = Runtime::new(&format!("xw{}", std::process::id()))?;
    let mut views = triq_views::Views::new(rt, &egui::Context::default());
    triq_peripheral_xbox::views(&mut views)?;
    let kinds: Vec<String> = views.runtime().inventory().factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(kinds, [CONTROLLER_VIEW]);
    Ok(())
}
