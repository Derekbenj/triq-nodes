//! What this crate adds to a window of views, drawn without a window: the views of the messages it
//! sends and hears, which are a depth map and a camera's picture. Each is kept with its message. Each is created and wired from outside, as the
//! workbench does it, and draws what it receives in a pane of its own.
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{NodeInfo, Remote};
use triq_algorithm_stereo_depth::views;
use triq_message_types::{CONTROLLER_VIEW, DEPTH_VIEW, Depth, DepthViewParams, FRAME_VIEW, Frame, POSE_VIEW};
use triq_views::Views;
use triq_views::egui::{self, accesskit::Role};

/// A pretend camera and depth node, in a runtime of their own.
#[derive(Ports)]
struct Props {
    image: Output<[u8], Frame>,
    depth: Output<[f32], Depth>,
}

const RED: [u8; 4] = [255, 0, 0, 255];
/// How far away everything in the pretend depth map is.
const METRES: f32 = 5.0;

impl Props {
    /// One red frame, and a depth map of a wall.
    fn perform(&self, number: u64) -> triq::Result {
        let pixels: Vec<u8> = RED.iter().copied().cycle().take(4 * 3 * 4).collect();
        self.image.send_slice_with(&pixels, Frame { width: 4, height: 3, number })?;
        let header = Depth { width: 8, height: 6, number, known_permille: 1000, ..Default::default() };
        self.depth.send_slice_with(&[METRES; 8 * 6], header)?;
        Ok(())
    }
}

/// The window's state: its views, made with the window, which is there from its first frame on.
type Window<'a> = Harness<'a, Option<Views>>;

fn shows(harness: &Window<'_>, label: &str) -> bool {
    harness.query_all_by_label_contains(label).next().is_some()
}

/// Draw frames until `done` holds; false when five seconds pass first.
fn until(harness: &mut Window<'_>, mut done: impl FnMut(&Window<'_>) -> bool) -> bool {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        harness.step();
        if done(harness) || Instant::now() > deadline {
            return done(harness);
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// How often the name of a view is in the window: in the list on the left, and on the bar above its pane.
fn named(harness: &Window<'_>, view: &str) -> usize {
    harness.query_all_by_role_and_label(Role::Button, view).count()
}

fn node(remote: &Remote, name: &str) -> Option<NodeInfo> {
    remote.inventory().expect("inventory").nodes.into_iter().find(|node| node.name == name)
}

#[test]
fn a_depth_map_and_a_camera_picture_are_each_drawn_in_a_view_wired_to_them() -> triq::Result {
    let (stage, home) = (format!("stage{}", std::process::id()), format!("depth-views{}", std::process::id()));
    let stage_runtime = Runtime::new(&stage)?;
    let props: Props = stage_runtime.attach("props")?;
    // The views are made as `triq_views::run` makes them for `main`, and the crate is asked for its kinds.
    let mut harness = Harness::builder().with_size(egui::vec2(1200.0, 800.0)).wgpu().build_ui_state(
        |ui, state: &mut Option<Views>| {
            let made = || {
                let mut window = Views::new(Runtime::new(&home).expect("a runtime"), ui.ctx());
                views(&mut window).expect("the kinds of view");
                window
            };
            state.get_or_insert_with(made).show(ui);
        },
        None,
    );
    harness.step();
    assert!(shows(&harness, "Views appear here"));

    // Its runtime offers both kinds to whoever looks, which is how the workbench comes to list them.
    let remote = Remote::open(&home)?;
    let offered: Vec<String> = remote.inventory()?.factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(offered, [DEPTH_VIEW, FRAME_VIEW]);

    // Any program may create them and wire them: here to a pretend depth node and camera.
    remote.spawn(DEPTH_VIEW, "depth", Placement::Dedicated, json!(null))?;
    remote.spawn(FRAME_VIEW, "left", Placement::Dedicated, json!(null))?;
    for (output, input) in [("depth", "depth/depth"), ("image", "left/image")] {
        triq::connect(&format!("{stage}/props/{output}"), &format!("{home}/{input}"))?;
    }
    let live =
        |name| node(&remote, name).is_some_and(|node| node.inputs[0].sources.iter().any(|source| source.connected));
    assert!(until(&mut harness, |_| ["depth", "left"].into_iter().all(live)));

    // Each is listed, has a pane, and draws what it receives.
    let mut number = 0;
    let drawn = until(&mut harness, |harness| {
        number += 1;
        props.perform(number).expect("send");
        shows(harness, "8 x 6, map") && shows(harness, "4 x 3, frame")
    });
    assert!(drawn, "the depth map and the picture");
    assert_eq!(["depth", "left"].map(|view| named(&harness, view)), [2, 2]);
    harness.run_steps(2);
    let wall = DepthViewParams::default().colour(METRES).to_array();
    let saved = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("depth-views.png");
    match harness.render() {
        Ok(window) => {
            assert!(window.pixels().any(|pixel| pixel.0 == RED), "the camera's red frame is in the window");
            assert!(window.pixels().any(|pixel| pixel.0 == wall), "the wall's colour is in the window");
            window.save(&saved).map_err(|error| triq::Error::Other(error.to_string()))?;
        }
        Err(reason) => eprintln!("no picture: {reason}"),
    }

    // Removed from anywhere, the views leave the window.
    for name in ["depth", "left"] {
        remote.remove(name)?;
    }
    assert!(until(&mut harness, |harness| shows(harness, "Views appear here")));
    Ok(())
}

#[test]
fn a_window_that_has_the_view_of_a_picture_already_takes_this_crates_views_as_well() -> triq::Result {
    // A program asks every crate it uses for its views, and others were asked first: one with
    // cameras, which has the view of a picture too. Each view is in the window once.
    let rt = Runtime::new(&format!("both{}", std::process::id()))?;
    let mut window = Views::new(rt, &egui::Context::default());
    triq_message_types::views(&mut window)?;
    views(&mut window)?;
    let offered: Vec<String> = window.runtime().inventory().factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(offered, [CONTROLLER_VIEW, DEPTH_VIEW, FRAME_VIEW, POSE_VIEW]);
    Ok(())
}
