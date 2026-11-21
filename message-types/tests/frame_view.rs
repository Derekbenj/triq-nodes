//! The frame view, drawn without a window, with a pretend camera sending to it.
//! The view is a node the runtime runs; the window draws what it left.
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{FRAME_VIEW, Frame, FrameViews, scaled};
use triq_views::Kind;

#[derive(Ports)]
struct Camera {
    image: Output<[u8], Frame>,
}

const RED: [u8; 4] = [255, 0, 0, 255];
const GREEN: [u8; 4] = [0, 255, 0, 255];

/// Send a frame of one colour.
fn send(camera: &Camera, width: u32, height: u32, number: u64, colour: [u8; 4]) -> triq::Result {
    let pixels: Vec<u8> = colour.iter().copied().cycle().take((width * height * 4) as usize).collect();
    camera.image.send_slice_with(&pixels, Frame { width, height, number })?;
    Ok(())
}

type Window<'a> = Harness<'a, Option<FrameViews>>;

/// A window with every view in it, side by side, each under its name and with the same room.
/// The views are made with the window that draws them, which is there from its first frame on.
fn window(rt: &Runtime, size: [f32; 2]) -> Window<'_> {
    Harness::builder().with_size(size).wgpu().build_ui_state(
        move |ui, views: &mut Option<FrameViews>| {
            let views = views.get_or_insert_with(|| FrameViews::new(rt, ui.ctx()).expect("the views"));
            let names = views.names();
            ui.columns(names.len().max(1), |columns| {
                for (column, name) in columns.iter_mut().zip(&names) {
                    column.strong(name);
                    views.show(column, name);
                }
            });
        },
        None,
    )
}

/// The views there are, by name.
fn names(harness: &mut Window<'_>) -> Vec<String> {
    harness.state_mut().as_mut().map_or(Vec::new(), |views| views.names())
}

fn shows(harness: &Window<'_>, label: &str) -> bool {
    harness.query_all_by_label_contains(label).next().is_some()
}

/// Draw frames until `label` is on screen; false when two seconds pass first.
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

/// Whether the window, as drawn, has a pixel of exactly this colour. `None` without a GPU to draw with.
fn drawn<State>(harness: &mut Harness<'_, State>, colour: [u8; 4]) -> Option<bool> {
    harness.run_steps(2);
    let window = harness.render().ok()?;
    Some(window.pixels().any(|pixel| pixel.0 == colour))
}

#[test]
fn a_frame_view_draws_the_newest_frame_it_received() -> triq::Result {
    let rt = Runtime::builder(&format!("fv{}", std::process::id())).pool("views", 2).start()?;
    let camera: Camera = rt.attach("camera")?;
    let mut harness = window(&rt, [520.0, 260.0]);
    harness.step();
    assert!(names(&mut harness).is_empty(), "there is no view until one is asked for");

    // A view is a node like any other: created from a factory, placed on a pool, and wired by its input.
    let view = |rt: &Runtime| rt.inventory().nodes.into_iter().find(|node| node.name == "left").expect("its node");
    assert!(!rt.inventory().factories[0].local, "the runtime runs the views, not the window");
    rt.spawn_kind(FRAME_VIEW, "left", Placement::pool("views"), json!(null))?;
    rt.connect("camera/image", "left/image")?;
    assert!(until_shows(&mut harness, "no frame yet") && shows(&harness, "left"));
    let node = view(&rt);
    assert_eq!((node.kind.as_str(), node.inputs[0].port.message.to_string().as_str()), (FRAME_VIEW, "u8[] + Frame"));
    assert_eq!(node.placement, Some(Placement::pool("views")));

    // The picture on screen is the picture that was sent.
    send(&camera, 4, 3, 7, RED)?;
    assert!(until_shows(&mut harness, "4 x 3, frame 7"));
    assert!(view(&rt).runs > 0, "the frame was taken on the pool's thread");
    assert_ne!(drawn(&mut harness, RED), Some(false), "the frame is drawn");
    assert_ne!(drawn(&mut harness, GREEN), Some(true));

    // Of several frames that arrive between two draws, the newest is shown. Frames may change size.
    send(&camera, 4, 3, 8, RED)?;
    send(&camera, 8, 2, 9, GREEN)?;
    assert!(until_shows(&mut harness, "8 x 2, frame 9"));
    assert_ne!(drawn(&mut harness, GREEN), Some(false));
    assert_ne!(drawn(&mut harness, RED), Some(true));

    // A frame that is not what its header says is refused, and the last good one stays.
    camera.image.send_slice_with(&[0; 12], Frame { width: 4, height: 4, number: 10 })?;
    assert!(until_shows(&mut harness, "frame 10: 12 bytes is not 4 x 4 pixels"));
    assert!(shows(&harness, "8 x 2, frame 9"));
    send(&camera, 2, 2, 11, RED)?;
    assert!(until_shows(&mut harness, "2 x 2, frame 11"));
    assert!(!shows(&harness, "is not"), "the complaint goes when a good frame comes");

    // A paused view keeps what it shows.
    rt.pause("left")?;
    send(&camera, 2, 2, 12, GREEN)?;
    std::thread::sleep(Duration::from_millis(100));
    harness.run_steps(5);
    assert!(shows(&harness, "frame 11"));
    rt.resume("left")?;
    assert!(until_shows(&mut harness, "frame 12"));

    // A large frame is drawn like a small one.
    send(&camera, 1920, 1080, 13, RED)?;
    assert!(until_shows(&mut harness, "1920 x 1080, frame 13"));
    assert_ne!(drawn(&mut harness, RED), Some(false));

    // Two views side by side, for a picture a human can look at.
    rt.spawn_kind(FRAME_VIEW, "right", Placement::Dedicated, json!(null))?;
    rt.connect("camera/image", "right/image")?;
    send(&camera, 64, 48, 14, [40, 120, 220, 255])?;
    assert!(until_shows(&mut harness, "right") && until_shows(&mut harness, "64 x 48, frame 14"));
    let picture = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("frame-view.png");
    match harness.render() {
        Ok(image) => image.save(&picture).map_err(|error| triq::Error::Other(error.to_string()))?,
        Err(reason) => eprintln!("no picture: {reason}"),
    }

    rt.remove("left")?;
    rt.remove("right")?;
    let deadline = Instant::now() + Duration::from_secs(2);
    while !names(&mut harness).is_empty() && Instant::now() < deadline {
        harness.step();
    }
    assert!(names(&mut harness).is_empty(), "a view that is removed leaves the window");
    Ok(())
}

#[test]
fn a_picture_fills_its_room_and_is_made_from_the_pixels_that_takes() -> triq::Result {
    let rt = Runtime::builder(&format!("fr{}", std::process::id())).pool("views", 2).start()?;
    let camera: Camera = rt.attach("camera")?;
    let mut harness = window(&rt, [800.0, 600.0]);
    rt.spawn_kind(FRAME_VIEW, "one", Placement::pool("views"), json!(null))?;
    rt.connect("camera/image", "one/image")?;
    assert!(until_shows(&mut harness, "no frame yet"));
    // Keep sending a camera's frames until the window says something about them.
    let mut number = 0;
    let mut filmed_until = |harness: &mut Window<'_>, label: &str| {
        let deadline = Instant::now() + Duration::from_secs(2);
        while !shows(harness, label) && Instant::now() < deadline {
            number += 1;
            send(&camera, 1920, 1080, number, RED).expect("send");
            std::thread::sleep(Duration::from_millis(5));
            harness.step();
        }
        shows(harness, label)
    };

    // A view alone has the window to itself: its picture is as wide as that, and keeps its shape.
    assert!(filmed_until(&mut harness, "1920 x 1080"));
    let picture = harness.get_by_role(Role::Image).rect();
    assert!(picture.width() > 760.0 && (picture.width() / picture.height() - 16.0 / 9.0).abs() < 0.01, "{picture:?}");
    // Drawn some 440 rows tall, it is made from every second row and column of what the camera sent.
    assert!(filmed_until(&mut harness, "drawn from 960 x 540"));

    // A second view leaves each half the room. The pictures are smaller, and made from fewer pixels.
    rt.spawn_kind(FRAME_VIEW, "two", Placement::pool("views"), json!(null))?;
    rt.connect("camera/image", "two/image")?;
    assert!(filmed_until(&mut harness, "drawn from 480 x 270"));
    let pictures: Vec<_> = harness.query_all_by_role(Role::Image).map(|picture| picture.rect()).collect();
    assert!(pictures.len() == 2 && pictures.iter().all(|picture| picture.width() < 400.0), "{pictures:?}");
    assert!(!shows(&harness, "drawn from 960 x 540"), "both are");
    Ok(())
}

#[test]
fn a_view_that_is_not_drawn_makes_no_pictures() -> triq::Result {
    let rt = Runtime::builder(&format!("fh{}", std::process::id())).pool("views", 1).start()?;
    let camera: Camera = rt.attach("camera")?;
    // A window that draws its view only while it is open, as one does that lets its views be closed.
    let mut harness = Harness::builder().with_size([520.0, 260.0]).wgpu().build_ui_state(
        |ui, (views, open): &mut (Option<FrameViews>, bool)| {
            let views = views.get_or_insert_with(|| FrameViews::new(&rt, ui.ctx()).expect("the views"));
            for name in views.names() {
                if *open {
                    views.show(ui, &name);
                }
            }
        },
        (None, true),
    );
    let shows = |harness: &Harness<'_, _>, label: &str| harness.query_all_by_label_contains(label).next().is_some();
    let link = |rt: &Runtime| {
        let view = rt.inventory().nodes.into_iter().find(|node| node.name == "seen").expect("its node");
        view.inputs[0].sources[0].clone()
    };
    // Draw until something holds; false when two seconds pass first.
    let until = |harness: &mut Harness<'_, _>, done: &dyn Fn(&Harness<'_, _>) -> bool| {
        let deadline = Instant::now() + Duration::from_secs(2);
        while !done(harness) && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(2));
            harness.step();
        }
        done(harness)
    };
    rt.spawn_kind(FRAME_VIEW, "seen", Placement::pool("views"), json!(null))?;
    rt.connect("camera/image", "seen/image")?;
    assert!(until(&mut harness, &|harness| shows(harness, "no frame yet")) && link(&rt).connected);
    send(&camera, 16, 12, 1, RED)?;
    assert!(until(&mut harness, &|harness| shows(harness, "frame 1")));

    // Closed, the view still takes every frame, so that none counts as lost. It makes no
    // picture of them, and does not ask the window to draw.
    harness.state_mut().1 = false;
    harness.run_steps(3);
    send(&camera, 16, 12, 2, GREEN)?;
    assert!(until(&mut harness, &|_| link(&rt).received == 2));
    harness.run_steps(3);
    send(&camera, 16, 12, 3, GREEN)?;
    std::thread::sleep(Duration::from_millis(100));
    assert!(
        link(&rt).received == 3 && !harness.ctx.has_requested_repaint(),
        "nobody looks, so nothing asks to be drawn"
    );

    // Opened again, it shows what it last made a picture of, and the next frame as it comes.
    harness.state_mut().1 = true;
    harness.run_steps(3);
    assert!(
        shows(&harness, "frame 1")
            && drawn(&mut harness, RED) != Some(false)
            && drawn(&mut harness, GREEN) != Some(true)
    );
    send(&camera, 16, 12, 4, GREEN)?;
    assert!(until(&mut harness, &|harness| shows(harness, "frame 4")));
    assert_eq!((link(&rt).received, link(&rt).lost), (4, 0));
    Ok(())
}

#[test]
fn a_view_takes_every_frame_as_it_comes() -> triq::Result {
    let rt = Runtime::builder(&format!("fw{}", std::process::id())).pool("views", 1).start()?;
    let camera: Camera = rt.attach("camera")?;
    let mut harness = window(&rt, [520.0, 260.0]);
    rt.spawn_kind(FRAME_VIEW, "fast", Placement::pool("views"), json!(null))?;
    rt.connect("camera/image", "fast/image")?;
    let link = |rt: &Runtime| {
        let view = rt.inventory().nodes.into_iter().find(|node| node.name == "fast").expect("its node");
        view.inputs[0].sources[0].clone()
    };
    assert!(until_shows(&mut harness, "no frame yet") && link(&rt).connected);

    // Two hundred frames a second, far more than a window shows. Slices wait in a queue
    // of two, so a view that only looked now and then would find some gone.
    for number in 1..=100 {
        send(&camera, 16, 12, number, RED)?;
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(until_shows(&mut harness, "16 x 12, frame 100"));
    assert_eq!((link(&rt).received, link(&rt).lost), (100, 0), "the view saw every one");

    // The window is not kept drawing to look for pictures: a view asks for it when it has a new one.
    harness.run_steps(5);
    assert!(!harness.ctx.has_requested_repaint(), "nothing new, nothing to draw");
    send(&camera, 16, 12, 101, GREEN)?;
    let deadline = Instant::now() + Duration::from_secs(2);
    while !harness.ctx.has_requested_repaint() && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(harness.ctx.has_requested_repaint(), "a new picture asks the window to draw");
    assert!(until_shows(&mut harness, "frame 101"));
    Ok(())
}

#[test]
fn a_large_picture_is_scaled_down_by_averaging() {
    // Four by four pixels: the left half white, the right half black on top and red below.
    let (white, black, red) = ([255; 4], [0, 0, 0, 255], RED);
    let rows = [
        [white, white, black, black],
        [white, white, black, black],
        [white, white, red, red],
        [white, white, red, red],
    ];
    let pixels: Vec<u8> = rows.iter().flatten().flatten().copied().collect();

    // Drawn with as many rows as it has, it is taken as it is. So is one that was never drawn.
    for drawn in [4, 0] {
        let whole = scaled(&pixels, 4, 4, drawn);
        assert_eq!((whole.size, whole.pixels[2].to_array(), whole.pixels[10].to_array()), ([4, 4], black, red));
    }
    // Drawn with two rows, each pixel is the average of a square of four.
    let half = scaled(&pixels, 4, 4, 2);
    assert_eq!(half.size, [2, 2]);
    let colours: Vec<[u8; 4]> = half.pixels.iter().map(|pixel| pixel.to_array()).collect();
    assert_eq!(colours, [white, black, white, red]);
    let mixed = scaled(&pixels, 4, 4, 1);
    assert_eq!((mixed.size, mixed.pixels[0].to_array()), ([1, 1], [191, 127, 127, 255]));
    // It never comes out with fewer rows than it is drawn with: for three, all four are kept.
    assert_eq!(scaled(&pixels, 4, 4, 3).size, [4, 4]);

    // A camera's frame comes down by whole steps, and keeps its shape.
    let frame = vec![200u8; 1920 * 1080 * 4];
    let sizes = [360, 450, 540, 541, 2000].map(|drawn| scaled(&frame, 1920, 1080, drawn).size);
    assert_eq!(sizes, [[640, 360], [960, 540], [960, 540], [1920, 1080], [1920, 1080]]);
    // One too thin to hold a whole square keeps a pixel across.
    assert_eq!(scaled(&vec![0u8; 2 * 100 * 4], 2, 100, 10).size, [1, 10]);
}

#[test]
fn several_crates_ask_for_the_view_of_a_picture_and_the_window_has_it_once() -> triq::Result {
    // A depth map is looked at beside the pictures it came from, and a simulator's cameras are
    // looked at too: each of those crates asks for this view, in whatever order the program
    // asks them. The first to ask adds it, and the others find it there.
    let rt = Runtime::new(&format!("fv{}-once", std::process::id()))?;
    let mut views = triq_views::Views::new(rt, &egui::Context::default());
    triq_message_types::views(&mut views)?;
    triq_message_types::views(&mut views)?;
    let kinds: Vec<String> = views.runtime().inventory().factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(kinds, [FRAME_VIEW]);
    Ok(())
}
