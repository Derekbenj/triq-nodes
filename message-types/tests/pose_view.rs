//! The pose view, drawn without a window, with a pretend rig sending to it.
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{POSE_VIEW, Pose, PoseViews};
use triq_views::Kind;

#[derive(Ports)]
struct Rig {
    pose: Output<Pose>,
}

fn shows(harness: &Harness<'_, PoseViews>, label: &str) -> bool {
    harness.query_all_by_label(label).next().is_some()
}

/// Draw frames until `done` holds; false when two seconds pass first.
fn until(harness: &mut Harness<'_, PoseViews>, done: impl Fn(&Harness<'_, PoseViews>) -> bool) -> bool {
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        harness.step();
        if done(harness) || Instant::now() > deadline {
            return done(harness);
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// A window as a program would draw it: every view under its name.
fn window(ui: &mut egui::Ui, views: &mut PoseViews) {
    for name in views.names() {
        ui.strong(&name);
        views.show(ui, &name);
    }
}

#[test]
fn a_pose_view_says_where_the_newest_pose_it_received_is() -> triq::Result {
    let rt = Runtime::new(&format!("pv{}", std::process::id()))?;
    let rig: Rig = rt.attach("rig")?;
    let mut harness =
        Harness::builder().with_size(egui::vec2(300.0, 200.0)).wgpu().build_ui_state(window, PoseViews::new(&rt)?);
    harness.step();
    assert!(harness.state_mut().names().is_empty(), "there is no view until one is asked for");

    // A view is a node like any other: created from a factory, and wired by its input.
    rt.spawn_kind(POSE_VIEW, "place", Placement::Dedicated, json!(null))?;
    rt.connect("rig/pose", "place/input")?;
    assert!(until(&mut harness, |harness| shows(harness, "place") && shows(harness, "nothing received yet")));
    let node = rt.inventory().nodes.into_iter().find(|node| node.name == "place").expect("the view's node");
    assert_eq!((node.kind.as_str(), node.inputs[0].port.message.to_string().as_str()), (POSE_VIEW, "Pose"));

    // Of several poses that arrive between two frames, the newest is drawn: x, y and z, to two places.
    rig.pose.send(Pose { translation: [9.0, 9.0, 9.0], ..Pose::IDENTITY })?;
    rig.pose.send(Pose { translation: [1.5, 2.25, -6.0], ..Pose::IDENTITY })?;
    assert!(until(&mut harness, |harness| shows(harness, "2.25")));
    assert!(shows(&harness, "1.50") && shows(&harness, "-6.00") && !shows(&harness, "9.00"));
    Ok(())
}
