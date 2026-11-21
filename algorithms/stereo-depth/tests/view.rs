//! The depth view, drawn without a window, with the test sending depth maps to it. Like
//! triq-simulator-bevy's frame view, the view is a node the runtime runs; the window draws what it left.
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_stereo_depth::{DEPTH_VIEW, DepthViewParams, DepthViews, Spacing};
use triq_message_types::Depth;
use triq_views::Kind;

#[derive(Ports)]
struct Maps {
    depth: Output<[f32], Depth>,
}

type Window<'a> = Harness<'a, Option<DepthViews>>;

/// A window with every depth view in it, side by side.
fn window(rt: &Runtime, size: [f32; 2]) -> Window<'_> {
    Harness::builder().with_size(size).wgpu().build_ui_state(
        move |ui, views: &mut Option<DepthViews>| {
            let views = views.get_or_insert_with(|| DepthViews::new(rt, ui.ctx()).expect("the views"));
            let names = views.names();
            ui.columns(names.len().max(1), |columns| {
                for (column, name) in columns.iter_mut().zip(&names) {
                    views.show(column, name);
                }
            });
        },
        None,
    )
}

fn shows(harness: &Window<'_>, label: &str) -> bool {
    harness.query_all_by_label_contains(label).next().is_some()
}

/// Draw until `label` is on screen; false when two seconds pass first.
fn until_shows(harness: &mut Window<'_>, label: &str) -> bool {
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        harness.step();
        if shows(harness, label) || Instant::now() > deadline {
            return shows(harness, label);
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// Whether the window, as drawn, has a pixel of exactly this colour. `None` without a GPU.
fn drawn(harness: &mut Window<'_>, colour: [u8; 4]) -> Option<bool> {
    harness.run_steps(2);
    let window = harness.render().ok()?;
    Some(window.pixels().any(|pixel| pixel.0 == colour))
}

fn map(maps: &Maps, width: u32, height: u32, number: u64, metres: f32) -> triq::Result {
    let header =
        Depth { width, height, number, compute_us: 1800, skew_us: 400, known_permille: 917, ..Default::default() };
    maps.depth.send_slice_with(&vec![metres; (width * height) as usize], header)?;
    Ok(())
}

#[test]
fn near_is_warm_far_is_cool_and_unknown_is_grey() {
    for spacing in [Spacing::Log, Spacing::Nearness] {
        let scale = DepthViewParams { spacing, ..Default::default() };
        let (near, far) = (scale.colour(0.6), scale.colour(19.0));
        assert!(near.r() > near.b() + 60, "{spacing:?}: {near:?}");
        assert!(far.b() > far.r() + 60, "{spacing:?}: {far:?}");
        let unknown = scale.colour(f32::NAN);
        assert!(unknown.r() == unknown.g() && unknown.g() == unknown.b(), "{unknown:?}");
        assert_eq!(scale.colour(f32::INFINITY), scale.colour(20.0), "too far to measure is as far as the scale goes");
        assert_eq!(scale.colour(0.1), scale.colour(0.5), "nearer than the scale is as near as it goes");
    }
}

/// From 1 m to 16 m: four doublings of distance.
fn one_to_sixteen(spacing: Spacing) -> DepthViewParams {
    DepthViewParams { near_m: 1.0, far_m: 16.0, spacing }
}

#[test]
fn on_a_log_scale_each_doubling_of_distance_is_the_same_step_of_colour() {
    let log = one_to_sixteen(Spacing::Log);
    for (metres, place) in [(1.0, 1.0), (2.0, 0.75), (4.0, 0.5), (8.0, 0.25), (16.0, 0.0)] {
        assert!((log.place(metres) - place).abs() < 1e-5, "{metres} m is at {}", log.place(metres));
    }
    assert!((log.middle() - 4.0).abs() < 1e-4, "{}", log.middle());
    // Evenly in nearness, the first doubling takes more than half of the colours, and the last a fifteenth.
    let nearness = one_to_sixteen(Spacing::Nearness);
    assert!(nearness.place(1.0) - nearness.place(2.0) > 0.5);
    assert!(nearness.place(8.0) - nearness.place(16.0) < 0.07);
    assert!((nearness.middle() - 32.0 / 17.0).abs() < 1e-4, "{}", nearness.middle());
}

#[test]
fn what_the_simulator_shows_takes_up_more_than_twice_as_much_of_the_default_scale_when_it_is_log() {
    // From where the rig starts, everything in triq-simulator-bevy's scene is between 2.6 and 14 m.
    let spread = |spacing| {
        let scale = DepthViewParams { spacing, ..Default::default() };
        scale.place(2.6) - scale.place(14.0)
    };
    let (log, nearness) = (spread(Spacing::Log), spread(Spacing::Nearness));
    assert!(log > 0.4 && nearness < 0.2, "log {log:.2}, nearness {nearness:.2}");
}

#[test]
fn settings_without_a_spacing_are_log_and_nearness_can_be_asked_for() -> serde_json::Result<()> {
    let before: DepthViewParams = serde_json::from_value(json!({ "near_m": 2.0, "far_m": 15.0 }))?;
    assert_eq!(before, DepthViewParams { near_m: 2.0, far_m: 15.0, spacing: Spacing::Log });
    let asked: DepthViewParams = serde_json::from_value(json!({ "spacing": "nearness" }))?;
    assert_eq!(asked.spacing, Spacing::Nearness);
    assert!(serde_json::from_value::<DepthViewParams>(json!({ "spacing": "sideways" })).is_err());
    Ok(())
}

#[test]
fn a_depth_view_draws_the_newest_map_and_what_it_says_about_itself() -> triq::Result {
    let rt = Runtime::builder(&format!("dv{}", std::process::id())).pool("views", 2).start()?;
    let maps: Maps = rt.attach("maps")?;
    let mut harness = window(&rt, [520.0, 320.0]);
    harness.step();
    assert!(!rt.inventory().factories.iter().find(|factory| factory.kind == DEPTH_VIEW).expect("offered").local);
    rt.spawn_kind(DEPTH_VIEW, "seen", Placement::pool("views"), json!(null))?;
    rt.connect("maps/depth", "seen/depth")?;
    assert!(until_shows(&mut harness, "no depth map yet"));
    let node = rt.inventory().nodes.into_iter().find(|node| node.name == "seen").expect("its node");
    assert_eq!(node.inputs[0].port.message.to_string(), "f32[] + Depth");

    let scale = DepthViewParams::default();
    map(&maps, 4, 3, 7, 0.6)?;
    assert!(until_shows(&mut harness, "4 x 3, map 7"));
    assert!(shows(&harness, "1.8 ms") && shows(&harness, "0.4 ms apart") && shows(&harness, "91% known"));
    assert_ne!(drawn(&mut harness, scale.colour(0.6).to_array()), Some(false), "near, drawn warm");

    map(&maps, 8, 2, 8, 15.0)?;
    assert!(until_shows(&mut harness, "8 x 2, map 8"));
    assert_ne!(drawn(&mut harness, scale.colour(15.0).to_array()), Some(false), "far, drawn cool");
    assert_ne!(drawn(&mut harness, scale.colour(0.6).to_array()), Some(true), "the old map is gone");

    // A map that is not what its header says is refused, and the last good one stays.
    maps.depth.send_slice_with(&[1.0; 12], Depth { width: 4, height: 4, number: 9, ..Default::default() })?;
    assert!(until_shows(&mut harness, "map 9: 12 numbers is not 4 x 4"));
    assert!(shows(&harness, "8 x 2, map 8"));

    // The scale can change while it runs. The legend says what its middle colour is: on a log
    // scale from 1 to 10 m, 3.2 m; evenly in nearness, 1.8 m.
    rt.set_params("seen", json!({ "near_m": 1.0, "far_m": 10.0 }))?;
    map(&maps, 4, 3, 10, 5.0)?;
    assert!(until_shows(&mut harness, "map 10") && shows(&harness, "1.0 m") && shows(&harness, "10.0 m"));
    assert!(shows(&harness, "3.2 m"), "the middle of the log scale");
    let log = DepthViewParams { near_m: 1.0, far_m: 10.0, spacing: Spacing::Log };
    assert_ne!(drawn(&mut harness, log.colour(5.0).to_array()), Some(false));
    rt.set_params("seen", json!({ "near_m": 1.0, "far_m": 10.0, "spacing": "nearness" }))?;
    map(&maps, 4, 3, 11, 5.0)?;
    assert!(until_shows(&mut harness, "map 11") && shows(&harness, "1.8 m"), "the middle, evenly in nearness");
    let nearness = DepthViewParams { spacing: Spacing::Nearness, ..log };
    assert_ne!(log.colour(5.0), nearness.colour(5.0));
    assert_ne!(drawn(&mut harness, nearness.colour(5.0).to_array()), Some(false));

    // A large map is drawn from fewer of its numbers.
    map(&maps, 1280, 720, 12, 3.0)?;
    assert!(until_shows(&mut harness, "1280 x 720, map 12, drawn from"));
    let picture = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("depth-view.png");
    if let Ok(image) = harness.render() {
        image.save(&picture).map_err(|error| triq::Error::Other(error.to_string()))?;
    }

    rt.remove("seen")?;
    let deadline = Instant::now() + Duration::from_secs(2);
    while harness.state_mut().as_mut().is_some_and(|views| !views.names().is_empty()) && Instant::now() < deadline {
        harness.step();
    }
    assert!(
        harness.state_mut().as_mut().is_some_and(|views| views.names().is_empty()),
        "a view that is removed leaves"
    );
    Ok(())
}
